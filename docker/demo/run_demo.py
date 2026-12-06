#!/usr/bin/env python3
"""Offline Blox-Net demo: physics-based parts only (no VLM / OpenAI calls).

For each design in docker/designs/*.json (same JSON schema the VLM is asked to output in
bloxnet/pipelines/whole_structure.py::decide_positions_prompts), built from the bundled
blockset blocksets/printed_blocks.json:

 1. blockset check (same logic as scripts/verify_design_blocks.py)
 2. bloxnet.pipelines.whole_structure.stability_check  (sequential, block-by-block PyBullet
    stability check used by the generation pipeline to trigger VLM stability corrections)
 3. perturbation_analysis.run_perturbation_analysis    (upstream Monte-Carlo perturbation
    redesign), run twice: "upstream" (unchanged) and "drift_fixed" (needs_perturbation wrapped
    so it restores the block position it moves while probing; upstream leaves every probed
    block ~4 mm off per pass, i.e. ~12 mm after the 3 passes)
 4. robustness metric (ours, a proxy for robot placement error): MC_TRIALS assemblies with
    every block displaced by N(0, MC_SIGMA_MM) in x/y and dropped in order; a trial succeeds if
    no block moves > 10 mm or rotates > 0.1 rad during 500 steps (thresholds of
    Structure.check_stability). Computed before and after perturbation redesign.

Prints "[demo] RESULT: PASS" if every design was processed, every design meant to be stable
passes stability_check before and after the (drift_fixed) redesign, and the deliberately
unstable design ("*_unstable") is flagged by stability_check. The upstream variant is reported
but does not gate the result.
"""
import argparse
import copy
import glob
import json
import os
import sys
import time

import numpy as np
import pybullet as p
import pybullet_data
from PIL import Image

from bloxnet.pipelines.whole_structure import blocks_from_json, stability_check
from bloxnet.pybullet.pybullet_images import get_imgs
from bloxnet.structure import Assembly, Structure
from bloxnet.utils.transform_utils import angular_error, quat2mat
from perturbation_analysis.perturbation_utils import check_block_status
import perturbation_analysis.run_perturbation_analysis as rpa
from perturbation_analysis.perturbation_utils import needs_perturbation as _upstream_needs
from perturbation_analysis.run_perturbation_analysis import run_perturbation_analysis


def _needs_perturbation_restoring(block, assembly):
    """Upstream needs_perturbation, but restores the block position afterwards (upstream
    leaves the block at its last sampled position, i.e. up to 4 mm away, on every pass)."""
    saved = list(block.position)
    res = _upstream_needs(block, assembly)
    block.position = saved
    assembly.structure.set_block_by_id(block.id, block)
    return res


def run_redesign(assembly, fixed):
    rpa.needs_perturbation = _needs_perturbation_restoring if fixed else _upstream_needs
    return run_perturbation_analysis(assembly)

REPO = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))


def verify_blockset(blocks, blockset):
    """Mirror of scripts/verify_design_blocks.verify_assembly: 0 ok, 1 too many, 2 unknown."""
    avail = [[b["number_available"], sorted(b["dimensions"].values())] for b in blockset.values()]
    ret = 0
    for blk in blocks:
        dims = [a[1] for a in avail]
        if sorted(blk.dimensions) in dims:
            i = dims.index(sorted(blk.dimensions))
            avail[i][0] -= 1
            if avail[i][0] < 0:
                ret = max(ret, 1)
        else:
            ret = 2
    return ret


def structure_settles(blocks, pos_thr=0.01, rot_thr=0.1, steps=500):
    s = Structure()
    s.add_blocks(blocks)
    s.place_blocks()
    ids = [b.id for b in s.structure]
    before = [p.getBasePositionAndOrientation(i) for i in ids]
    p.setTimeStep(1.0 / 240.0)
    for _ in range(steps):
        p.stepSimulation()
    worst_pos, worst_rot = 0.0, 0.0
    for i, (p1, q1) in zip(ids, before):
        p2, q2 = p.getBasePositionAndOrientation(i)
        worst_pos = max(worst_pos, float(np.linalg.norm(np.array(p2) - np.array(p1))))
        worst_rot = max(worst_rot, float(np.linalg.norm(
            angular_error(quat2mat(np.array(q2)), quat2mat(np.array(q1))))))
    return worst_pos < pos_thr and worst_rot < rot_thr, worst_pos, worst_rot


def robustness(blocks, trials, sigma_mm, seed):
    rng = np.random.default_rng(seed)
    ok = 0
    for _ in range(trials):
        noisy = copy.deepcopy(blocks)
        for b in noisy:
            dx, dy = rng.normal(0.0, sigma_mm, 2)
            x, y, z = b.position
            b.position = [x + dx, y + dy, z + 2.0]
        ok += structure_settles(noisy)[0]
    return ok / trials


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default="out")
    ap.add_argument("--designs", default=os.environ.get("DESIGNS", ""))
    ap.add_argument("--trials", type=int, default=int(os.environ.get("MC_TRIALS", 30)))
    ap.add_argument("--sigma", type=float, default=float(os.environ.get("MC_SIGMA_MM", 2.0)))
    args = ap.parse_args()

    p.connect(p.DIRECT)
    p.setAdditionalSearchPath(pybullet_data.getDataPath())
    with open(os.path.join(REPO, "blocksets/printed_blocks.json")) as f:
        blockset = json.load(f)

    files = sorted(glob.glob(os.path.join(REPO, "docker/designs/*.json")))
    if args.designs:
        want = set(args.designs.split(","))
        files = [f for f in files if os.path.splitext(os.path.basename(f))[0] in want]

    rows, ok_all = [], True
    for fpath in files:
        name = os.path.splitext(os.path.basename(fpath))[0]
        expect_stable = not name.endswith("_unstable")
        t0 = time.time()
        print(f"\n[demo] ===== design: {name} =====", flush=True)
        with open(fpath) as f:
            design = json.load(f)
        blocks = blocks_from_json(design)
        bs = verify_blockset(blocks, blockset)
        print(f"[demo] {name}: {len(blocks)} blocks, blockset check = "
              f"{['ok', 'too many of a block', 'unknown block'][bs]}")

        stable, unstable_block, pos_delta, _, _ = stability_check(blocks)
        msg = "stable" if stable else (f"UNSTABLE at block '{unstable_block.gpt_name}', "
                                       f"pos delta (mm) = {np.round(pos_delta, 1).tolist()}")
        print(f"[demo] {name}: sequential stability_check -> {msg}")

        structure = Structure()
        structure.add_blocks(blocks)
        structure.place_blocks()
        iso = Image.fromarray(get_imgs(keys=["isometric"], axes=True, labels=False))
        assembly = Assembly(structure=structure, to_build=name, structure_directory=args.out,
                            isometric_image=iso, available_blocks_json=blockset,
                            assembly_num=0)
        orig = copy.deepcopy(structure.structure)
        nominal_before = structure_settles(copy.deepcopy(orig))
        rob_before = robustness(orig, args.trials, args.sigma, seed=0)
        print(f"[demo] {name}: before redesign: settles={nominal_before[0]} "
              f"(max drift {1000 * nominal_before[1]:.2f} mm), robustness "
              f"{rob_before:.2f} ({args.trials} trials, sigma {args.sigma} mm)", flush=True)

        if not stable:
            rows.append(dict(design=name, blocks=len(blocks), blockset=bs, stable=False,
                             rob_before=rob_before, rob_after=None, max_shift_mm=None,
                             rob_after_fixed=None, max_shift_fixed_mm=None,
                             stable_after=None, seconds=round(time.time() - t0, 1)))
            if expect_stable:
                ok_all = False
            print(f"[demo] {name}: unstable design -> in Blox-Net this triggers a VLM stability"
                  f" correction (not run: no API); perturbation redesign skipped")
            continue

        res = {}
        for variant in ("upstream", "drift_fixed"):
            work = run_redesign(copy.deepcopy(assembly), fixed=(variant == "drift_fixed"))
            new_blocks = work.structure.structure
            shifts = [float(np.linalg.norm(np.array(a.position[:2]) - np.array(b.position[:2])))
                      for a, b in zip(orig, new_blocks)]
            st_after = stability_check(copy.deepcopy(new_blocks))[0]
            good = [check_block_status(b, work) for b in work.structure.structure]
            rob = robustness(copy.deepcopy(new_blocks), args.trials, args.sigma, seed=0)
            print(f"[demo] {name}: after redesign ({variant}): block xy shifts (mm) = "
                  f"{[round(x, 2) for x in shifts]}; stability_check={st_after}; "
                  f"blocks in good standing={sum(good)}/{len(good)}; robustness {rob:.2f}",
                  flush=True)
            work.human_friendly_save(os.path.join(args.out, name, variant))
            res[variant] = (rob, round(max(shifts), 2), bool(st_after))
        stable_after = res["drift_fixed"][2]
        rows.append(dict(design=name, blocks=len(blocks), blockset=bs, stable=True,
                         rob_before=rob_before, rob_after=res["upstream"][0],
                         max_shift_mm=res["upstream"][1], rob_after_fixed=res["drift_fixed"][0],
                         max_shift_fixed_mm=res["drift_fixed"][1], stable_after=stable_after,
                         seconds=round(time.time() - t0, 1)))
        if expect_stable and not stable_after:
            ok_all = False
        if not expect_stable:
            ok_all = False  # an "_unstable" design should have been flagged

    print("\n[demo] SUMMARY")
    print(f"{'design':15s} {'blocks':>6s} {'set':>4s} {'stable':>7s} {'rob_before':>10s} "
          f"{'rob_after':>9s} {'max_shift':>9s} {'rob_fixed':>9s} {'shift_fix':>9s} "
          f"{'stable_after':>12s} {'sec':>6s}")
    for r in rows:
        f = lambda v, fmt: "-" if v is None else format(v, fmt)
        print(f"{r['design']:15s} {r['blocks']:6d} {r['blockset']:4d} {str(r['stable']):>7s} "
              f"{f(r['rob_before'], '.2f'):>10s} {f(r['rob_after'], '.2f'):>9s} "
              f"{f(r['max_shift_mm'], '.2f'):>9s} {f(r['rob_after_fixed'], '.2f'):>9s} "
              f"{f(r['max_shift_fixed_mm'], '.2f'):>9s} {str(r['stable_after']):>12s} "
              f"{r['seconds']:6.1f}")
    os.makedirs(args.out, exist_ok=True)
    with open(os.path.join(args.out, "summary.json"), "w") as f:
        json.dump(rows, f, indent=2)
    ok_all = ok_all and len(rows) == len(files) and len(rows) > 0
    print(f"[demo] RESULT: {'PASS' if ok_all else 'FAIL'}")
    return 0 if ok_all else 1


if __name__ == "__main__":
    sys.exit(main())
