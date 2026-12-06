---
venue: ICRA
year: 2025
repo: Apgoldberg1__blox-net-coderelease
url: https://github.com/Apgoldberg1/blox-net-coderelease
commit: 9c42c63
paper: "Blox-Net: Generative Design-for-Robot-Assembly Using VLM Supervision, Physics Simulation, and a Robot with Reset"
languages: Python
ros: none
upstream_docker: none
replication_files: CLAUDE.md, Dockerfile, .dockerignore, docker/demo/run_demo.py, docker/designs/*.json (6 designs)
base_image: python:3.10-slim-bookworm
gpu_required: "no"
data: bundled (blocksets/printed_blocks.json) + 6 hand-written designs in the VLM output JSON format (no VLM-generated designs are shipped)
demo: CPU PyBullet sequential stability_check + upstream Monte-Carlo perturbation redesign on 6 designs, with a 2 mm placement-noise robustness metric before/after redesign
run_command: docker build --progress=plain -t osrr/apgoldberg1__blox-net-coderelease:demo . && docker run --rm --name osrr_bloxnet -u $(id -u):$(id -g) -v $PWD/out:/out osrr/apgoldberg1__blox-net-coderelease:demo
result: partial
result_detail: "6 designs: 5 stable, deliberately unstable one flagged; perturbation redesign ran on 5; robustness (30 trials, 2 mm noise) marginal sign 0.67->0.93, bridge 1.00->0.70, others unchanged (0.97-1.00); upstream needs_perturbation drifts blocks 12 mm; VLM generation/robot not reproducible"
fixes: no Dockerfile (added); pyvista omitted and opencv-python-headless used; no designs bundled so hand-written designs in VLM JSON schema were used; scripts/perturb_objects.py imports non-existent perturb_object (bypassed); needs_perturbation side effect (block left ~4 mm off per pass) reported and also run with a position-restoring wrapper
image_size: 1.23 GB
build_minutes: 12
work_minutes: 45
date: "2026-12-06"
---

## Summary

Blox-Net turns a word into a block design with GPT-4o (plus DALL-E), checks it in PyBullet, lets the
VLM fix unstable designs, rates and picks the best one, runs a Monte-Carlo **perturbation redesign** so that
small placement errors do not cause collisions or toppling, and builds it with a UR5. As instructed, the VLM
part was not used: no API key, and nothing was sent to OpenAI. The robot code is not released. The offline
physics parts were containerized (CPU-only, Python 3.10, PyBullet 3.2.6) and run on six hand-written
designs. The designs use the bundled blockset and the exact JSON format the VLM is asked to output. All
physics stages ran to completion headless and produced renders, `assembly.pkl` and `structure.json` files.
Result `partial`: the paper's headline numbers (63.5% top-1 VLM recognizability, near-perfect robot assembly
over 10 consecutive iterations) depend on the VLM and the robot and cannot be reproduced. The paper gives no
simulation-stability number to compare against.

## Repository

- `bloxnet/structure/` Block/Structure/Assembly. `Structure.place_blocks` drops blocks in order until they
  touch something. `check_stability` steps 500 times at 240 Hz; a block is stable if it moves < 1 cm and
  rotates < 0.1 rad.
- `bloxnet/pipelines/whole_structure.py`: prompts, `blocks_from_json`, sequential `stability_check`, and
  `generate_structure` (needs OpenAI).
- `perturbation_analysis/`: `needs_perturbation` flags a block if it is unstable, within 15 mm of a block
  at the same height, or unstable when moved 1-4 mm. `run_monte_carlo` tries 4 circles x 8 points
  (0.5-5 mm) and moves the block to the mean of the stable points. `run_perturbation_analysis` does 3 passes.
- No generated designs are shipped: `gpt_caching/` is gitignored, and the `__main__` of
  `run_perturbation_analysis.py` loads a pickle that is not in the repo.

## Steps

1. Read the README, `pyproject.toml` and the pipeline and perturbation code. There is no Dockerfile and no
   ROS. Every generation entry point calls `GPTClient` (OpenAI), so it is out of scope.
2. Wrote a `Dockerfile` on python:3.10-slim with pinned dependencies: numpy 1.26.4, scipy 1.13.1,
   pybullet 3.2.6 (cp310 wheel), opencv-python-headless and matplotlib. pyvista (optional renderer) was
   left out. The package was installed with `pip install --no-deps -e .`. The first build took about
   12 minutes, almost all of it slow pip downloads.
3. With no designs bundled, wrote 6 designs in the VLM positions-JSON schema from
   `blocksets/printed_blocks.json`: table, bridge, column, giraffe, sign_marginal (board centre of mass
   1.5 mm inside the post edge) and sign_unstable (board overhanging, expected to fall). All 6 pass the
   blockset count check, which uses the same logic as `scripts/verify_design_blocks.py`.
4. Wrote `docker/demo/run_demo.py`. It calls the upstream `blocks_from_json`, then `stability_check`, then
   `run_perturbation_analysis`. It adds a robustness metric of its own: 30 assemblies with every block
   offset by N(0, 2 mm) in x/y and dropped in order. An assembly succeeds if no block moves more than
   10 mm or rotates more than 0.1 rad in 500 steps.
5. First run: every block that was not redesigned still ended up exactly 12 mm off. Cause, an upstream side
   effect: `needs_perturbation._near_instability` sets `block.position` to each probe point and never
   restores it. Each pass leaves the block 4 mm away (last probe at 4 mm, 315 deg), so the 3 passes add up
   to 12 mm, whether or not the block needed redesign. The demo now runs two versions: `upstream`
   (unchanged) and `drift_fixed` (the same function, with a wrapper that puts the position back).
6. The first giraffe design had cylinder legs 30 mm apart, so they overlapped (radius 20) and
   `stability_check` flagged it. Moved the legs to y = +-21 mm and it was then stable.
7. `scripts/perturb_objects.py` imports `perturb_object`, which does not exist in
   `run_perturbation_analysis.py`. This script is broken upstream and was not used.
8. A root-owned `/out` was a nuisance on the host, so the container runs with `-u uid:gid` and
   `MPLCONFIGDIR=/tmp/mpl`.

## Result

```
[demo] sign_marginal: before redesign: settles=True (max drift 0.28 mm), robustness 0.67 (30 trials, sigma 2.0 mm)
[demo] sign_marginal: after redesign (upstream): block xy shifts (mm) = [12.0, 12.0, 8.88]; stability_check=True; blocks in good standing=3/3; robustness 0.87
[demo] sign_marginal: after redesign (drift_fixed): block xy shifts (mm) = [0.0, 0.0, 2.87]; stability_check=True; blocks in good standing=3/3; robustness 0.93
[demo] sign_unstable: sequential stability_check -> UNSTABLE at block 'board', pos delta (mm) = [-4.7, -0.1, -30.0]
[demo] SUMMARY
design          blocks  set  stable rob_before rob_after max_shift rob_fixed shift_fix stable_after    sec
bridge               6    0    True       1.00      0.00     12.00      0.70      5.00         True   58.3
column               5    0    True       1.00      1.00     12.00      1.00      0.00         True   27.4
giraffe              8    0    True       0.97      0.97     12.00      0.97      3.00         True   94.4
sign_marginal        3    0    True       0.67      0.87     12.00      0.93      2.87         True   16.4
sign_unstable        3    0   False       0.00         -         -         -         -         None    1.5
table                5    0    True       1.00      1.00     12.00      1.00      0.00         True   28.1
[demo] RESULT: PASS
```

Column key: `rob_*` is the share of 30 noisy assemblies that stayed standing. `rob_after` is the upstream
redesign and `rob_fixed` is the position-restoring version. `max_shift` is the largest x/y change of any
block after redesign. In the giraffe and bridge, 2 blocks per design are flagged as "near collision" even
after redesign ("good standing" 4/8 and 4/6). The 15 mm proximity threshold flags blocks that touch side by
side by design, and the Monte Carlo search radius is at most 5 mm, so redesign cannot clear the flag. On the
bridge, moving one deck beam 5 mm away from the other lowered robustness from 1.00 to 0.70. With the
upstream drift the bridge became unstable (0.00). The full run took about 4 minutes on 3 CPUs. Outputs go to
`out/<design>/<variant>/` (isometric renders before and after, `assembly.pkl`, `structure.json`) and
`out/summary.json`.

## How to reproduce

```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/Apgoldberg1__blox-net-coderelease.git
cd Apgoldberg1__blox-net-coderelease
docker build --progress=plain -t osrr/apgoldberg1__blox-net-coderelease:demo .
docker run --rm --name osrr_bloxnet -u $(id -u):$(id -g) -v $PWD/out:/out osrr/apgoldberg1__blox-net-coderelease:demo
# options: -e MC_TRIALS=30 -e MC_SIGMA_MM=2.0 -e DESIGNS=sign_marginal,table
```

## Limitations / notes

- Not reproducible here: VLM design generation, stability correction, rating and selection (OpenAI
  GPT-4o / DALL-E, commercial API; deliberately not used), and the UR5 robot assembly (hardware; code not
  released). The paper's numbers (63.5% top-1 recognizability, near-perfect robot assembly) depend on these.
- No VLM-generated designs are in the repo, so the designs were hand-written. They resemble VLM outputs
  only in format and blockset.
- The robustness metric is this replication's own simulation proxy for robot placement error, not the
  paper's metric.
- Upstream issues: `needs_perturbation` moves the blocks it probes and never moves them back (each
  non-redesigned block drifts 12 mm over 3 passes; for the bridge this breaks stability);
  `scripts/perturb_objects.py` imports a missing function; `Structure.place_blocks` ignores its `drop`
  argument; `README` setup pulls pyvista (VTK), which is optional.
- CPU-only; PyBullet DIRECT and TinyRenderer need no GPU.
