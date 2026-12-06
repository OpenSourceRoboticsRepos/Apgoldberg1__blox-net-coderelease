# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## What this is

Blox-Net (ICRA 2025, Goldberg et al.): generative design-for-robot-assembly. A VLM (OpenAI
GPT-4o, plus DALL-E for a reference image) turns a word ("Giraffe") into a block design from a
fixed blockset (`blocksets/printed_blocks.json`: 3D-printed cuboids/cylinders); PyBullet checks
the design block-by-block and feeds instability back to the VLM for correction; the VLM rates
recognizability and picks the best design; a Monte-Carlo **perturbation redesign** nudges blocks
so that small placement errors do not cause collisions/toppling; a UR5 with suction then builds
it (robot code is not released). Pure Python 3.10, no ROS, no neural-network training.

## Build

```bash
pip install -e .          # deps: pybullet, numpy, scipy, matplotlib, pandas, opencv, openai, pyvista
echo "OPENAI_API_KEY=..." > .env   # only needed for design generation
```

## Run

- Generation (needs OpenAI API): `python scripts/full_pipeline.py`, or
  `python scripts/run_pipeline_single_obj_parallel.py 'Bridge' --num_structures 15 --num_workers 10`.
  Outputs `gpt_caching/<slug>/` (prompts, responses, renders, `assembly_obj_<i>.pkl`, `best_assembly/`).
- Perturbation redesign: `perturbation_analysis/run_perturbation_analysis.py`
  (`__main__` loads `gpt_caching/rook-chess-piece/best_assembly/assembly.pkl`, which is not
  shipped). `scripts/perturb_objects.py` imports a `perturb_object` function that does not exist
  upstream (broken script).
- Rendering: `scripts/pretty_visualize.py` (pyvista), `bloxnet/pybullet/pybullet_images.get_imgs`.

## Architecture

- `bloxnet/structure/` - `Block` (mm units, quaternion), `Structure` (list of blocks;
  `place_blocks` resets PyBullet and drops each block in order until contact;
  `check_stability(id)` places blocks up to `id`, steps 500x at 240 Hz, stable if < 1 cm / 0.1 rad),
  `Assembly` (pickled dataclass with structure + images + ratings).
- `bloxnet/pipelines/whole_structure.py` - prompts (description, plan, order, positions JSON),
  `blocks_from_json` (VLM JSON -> blocks, z=1 m then dropped), `stability_check` (sequential),
  `generate_structure`. `ratings.py`, `bracket_selection.py` - VLM rating / selection.
- `bloxnet/prompts/prompt.py`, `bloxnet/utils/gpt_client.py` - cached OpenAI calls.
- `perturbation_analysis/` - `needs_perturbation` (block unstable/near-collision < 15 mm, or
  unstable when moved 1-4 mm on two circles), `run_monte_carlo` (samples 4 circles x 8 points,
  0.5-5 mm, moves block to the mean of stable samples), `run_perturbation_analysis` (3 passes).
  Note: `needs_perturbation` leaves the block at its last sampled position (side effect).

## Docker (replication)

`Dockerfile` (python:3.10-slim, CPU-only, pyvista omitted, headless OpenCV). Default command runs
`docker/demo/run_demo.py`, which evaluates the hand-written designs in `docker/designs/*.json`
(VLM output schema, bundled blockset) with the upstream `stability_check` and
`run_perturbation_analysis`, plus a placement-noise robustness metric before/after redesign,
and prints `[demo] RESULT: PASS|FAIL`. No API key is used; nothing is sent to OpenAI.

```bash
docker build --progress=plain -t osrr/apgoldberg1__blox-net-coderelease:demo .
docker run --rm --name osrr_bloxnet -u $(id -u):$(id -g) -v $PWD/out:/out osrr/apgoldberg1__blox-net-coderelease:demo
```
Env: `MC_TRIALS` (default 30), `MC_SIGMA_MM` (2.0), `DESIGNS` (comma list).
