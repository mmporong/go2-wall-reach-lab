# Go2 Wall Reach Lab

MuJoCo experiments for a Unitree Go2 with a D1 arm. The robot braces its front feet on a wall to work above its four-legged reach, and joint, contact, and link loads are computed along the way.

The arm sits on a bracket 150 mm ahead of the stock mount. On the stock mount, bracing on the wall gives no extra height; on the bracket it reaches 1.332 m against 1.175 m on four legs.

## Status

The combined model and a static wall-braced pose are verified in contact physics, including a check against the simulator settings recommended in the MuJoCo 4.0 tuning guide. RL training runs in WSL with `unitree_rl_mjlab`; on an RTX 3060 the Go2 walking task trains at about 50k steps/s with 8,192 environments. The transition into the pose, lever operation, and link stress analysis are not built yet.

## Setup

```bash
python -m venv .venv
.venv/Scripts/python -m pip install -e ".[test]"
.venv/Scripts/python tools/fetch_assets.py
.venv/Scripts/python -m pytest
```

Assets are pinned by commit and SHA-256 in `configs/assets.lock.json` and stay out of the repository.

Training uses a separate WSL environment. `configs/train_constraints.txt` pins MuJoCo 3.5 and `warp-lang` 1.12 for `mjlab` 1.2.0; `docs/train-throughput.md` has the install and benchmark commands.

## Main commands

```bash
python -m go2_wall.d1_estimate
python tools/run_matrix.py evidence/<run-id>
python tools/mount_study.py evidence/<run-id>
```

## Layout

- `configs/d1_parameters.json`: arm parameters, each graded by evidence
- `docs/parameters.md`: how missing arm data is estimated
- `docs/first-results.md`: load and reach results on the stock mount
- `docs/front-mount-results.md`: load and reach results on the front bracket
- `docs/train-throughput.md`: RL training throughput on an RTX 3060
- `src/go2_wall/`: model builder, static solver, pose search, physics hold
- `evidence/`: generated results
