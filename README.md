# Go2 Wall Reach Lab

MuJoCo experiments for a Unitree Go2 with a D1 arm. The robot braces its front feet on a wall to work above its four-legged reach, and joint, contact, and link loads are computed along the way.

## Status

The combined model and a static wall-braced pose are verified in contact physics. The transition into the pose, lever operation, and link stress analysis are not built yet.

## Setup

```bash
python -m venv .venv
.venv/Scripts/python -m pip install -e ".[test]"
.venv/Scripts/python tools/fetch_assets.py
.venv/Scripts/python -m pytest
```

Assets are pinned by commit and SHA-256 in `configs/assets.lock.json` and stay out of the repository.

## Main commands

```bash
python -m go2_wall.d1_estimate
python tools/run_matrix.py evidence/<run-id>
python tools/mount_study.py evidence/<run-id>
```

## Layout

- `configs/d1_parameters.json`: arm parameters, each graded by evidence
- `docs/parameters.md`: how missing arm data is estimated
- `docs/first-results.md`: first load and reach results
- `src/go2_wall/`: model builder, static solver, pose search, physics hold
- `evidence/`: generated results
