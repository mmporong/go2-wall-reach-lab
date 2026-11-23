# Go2 Wall Reach Lab

MuJoCo experiments for a Unitree Go2 with a D1 arm. The robot climbs onto a wall with its front feet, presses a lever above its four-legged reach, and climbs back down, and joint, contact, and link loads are computed along the way.

The arm sits on a bracket 150 mm ahead of the stock mount. On the stock mount, bracing on the wall gives no extra height; on the bracket it reaches 1.332 m against 1.175 m on four legs.

## Status

The wall-bracing task has passed all phase 1 milestones in simulation.

- A static wall-braced pose holds in contact physics, checked against the MuJoCo 4.0 tuning-guide settings.
- A quasi-static contact-sequence plan with a stance force controller climbs into the pose and back in 66 s (base tracking 8.6 mm, no torque saturation).
- The arm presses a wall lever at 1.28 m, which the four-legged pose cannot reach, past 40 degrees while the body moves 3.6 mm.
- Under 14 changed conditions the nominal plan succeeds 10 times; low friction (0.5 and below) is the main failure.
- Link loads and a bracket stress bound (14.5 MPa, beam theory) are computed over the whole mission and shown as an interactive heatmap and in captioned videos, one with each link coloured by its joint load.
- These loads hold under a change of integrator: against RK4 at 0.25 ms the bracket peak moves by 0.008 MPa and the peak torque ratio by 0.01. On the same robot tumbling freely, MuJoCo 4.0 RK4 is fourth order in the base orientation where MuJoCo 3.5 is second order.

Arm torques are judged against a limit derived from the rated payload; against the public URDF limit the arm shoulder would be overloaded. RL training runs in WSL with `unitree_rl_mjlab` at about 50k steps/s on an RTX 3060; it is not used for the Go2 wall climb.

## Phase 2 ship stair and valve results

The RBQ-10 and RB1 passed the 50-degree ship-stair opening task in two nominal MuJoCo replays. Starting on the floor, the robot completed 18 landings on stairs with a 19 cm rise and turned the 0.12 m valve lever through 90 degrees against 10 N m. It held the open angle for five seconds, released the lever, retracted its arm and stood for another five seconds, with its front feet on tread 5 and rear feet on tread 3. All 34 shared state and sensor arrays matched across both 127.75 s runs. Maximum foot displacement during manipulation was 4.440 mm against a 5 mm limit. On the 60-degree comparison stair, the body overlapped tread 3 during approach planning at 13.60 s. [Full replay](evidence/stair-open-20261122/nominal/mission.mp4) · [Valve close-up](evidence/stair-open-20261122/nominal/valve.mp4) · [Measurements and reproduction](evidence/stair-open-20261122/README.md)

The rainbow heatmap uses the RB1 mount wrench measured at each 1 ms step. With an assumed 80 × 6 mm aluminium section and 150 mm cantilever, the estimated peak equivalent stress was 76.775 MPa during ascent and 41.535 MPa during the valve stroke. The RBQ mounting plate's dimensions and material are unverified. [Rainbow heatmap](evidence/stair-open-20261122/stress/mount-stress.html) · [Peak section and thickness sensitivity](evidence/stair-open-20261122/stress/mount-stress.png)

On two independent sets of 16 perturbed starts, the RL Triage Agent selected and verified a contact-feedback controller that completed the strict 50-degree mission 12/16 times in each set. The unmodified PPO, fixed slowdown, joint tracking and recorded torque alone each completed 0/32. The selected controller opened the valve, released it and stayed on the stairs in 32/32 runs. Eight runs exceeded the 10 mm walking-slip limit. The controller uses an expert demonstration. A fixed choice of the same controller and a model with the failure observations withheld yielded the same result. The frozen PPO itself reached the work stance 0/32 times in its original walking environment. The on-body rainbow overlay follows the measured loads on the moving trunk, legs and arm on one 0 to 20 MPa scale: each link and the trunk are shaded along their length from the six-axis wrenches at their joints (assumed thin-wall sections), and a side panel zooms in on the two most loaded links and ranks the rest live. [First held-out run with body stress](evidence/rbq-agent-body-20261122/heatmap/agent-holdout.mp4) · [Valve close-up from the same run](evidence/rbq-agent-body-20261122/heatmap/agent-holdout-valve.mp4) · [Paired results and reproduction](evidence/rbq-agent-body-20261122/README.md) · [Earlier gait-phase test](evidence/stair-open-20261122/triage/rbq-host-ab-v1/README.md)

A separate CPU study optimized three controller coefficients on 72 rewarded rollouts. With PPO torque disabled in both arms, the learned contact-feedback coefficients raised strict mission success from 0/12 to 9/12 on new starts. The learned controller used an average feedback weight of 0.673. Full fixed feedback also succeeded in 9/12, on the same cases. Restoring the learned 0.30% contribution from the original PPO reduced strict success to 0/12. All variants used the same expert demonstration. [Paired learning experiment](evidence/rbq-agent-body-20261122/reward-policy/README.md)

The first single-proposal triage run reselected the failing learned policy. The revised agent excludes previously failed settings and tries new controls until one passes the strict development mission. It rejected its first proposal and adopted the learned contact-feedback policy with PPO torque disabled. On 12 further starts, strict mission success rose from 0/12 with the single proposal to 10/12 with the validated repair. Both had zero body collisions. The two remaining failures exceeded the walking-slip limit. The observation-free agent selected the same repair and full fixed feedback passed the same ten cases. [Actual proposals and physics receipts](evidence/rbq-agent-body-20261122/validated-repair/summary.json) · [Independent repair confirmation](evidence/rbq-agent-body-20261122/repair-confirmation/results.json)

### Earlier valve closing and return trials

On the 50-degree stair, the RBQ-10 and RB1 completed the physical sequence in 976.240 s. Starting from the floor with the gripper open, the robot closed the valve under load, held it at 89.757–90.068 degrees for five seconds, released it and cleared it for the remaining 860.176 s. It supported all 156 scheduled landings, turned 179.926 degrees on the upper platform and backed down to a stable stop within 28.22 mm of the starting point. The strict mission failed. Left rear stance slip exceeded 10 mm at 111.768 s. Left front calf contact with the left stair stringer reached 136.45 N. The support-force solver relaxed constraints on 604 ticks and failed on eight. All 34 shared sensor and state arrays matched across two independent runs. [Round-trip video](evidence/stair-corridor-20261121/local-repair/full/first/route-follow.mp4) · [Load heatmap](evidence/stair-corridor-20261121/local-repair/full/first/route-follow.heatmap.html) · [First slip and leg attribution](evidence/stair-corridor-20261121/local-repair/full/slip-attribution.json) · [Independent audit](evidence/stair-corridor-20261121/local-repair/full/independent-review.json)

With the valve removed, the 50-degree walk completed all 156 scheduled landings, the platform turn and the return to the floor at both 1 ms and 5 ms physics steps. For the fixed valve, the lateral walking reference has 53,020 poses. Across all 192,594 interpolated motor ticks, the minimum clearance from the closed lever is 6.96 mm and the largest foot position error is 1.96 mm. In the 60-degree comparison, the left rear foot exceeded the 2 mm planning tolerance at 38.06 s, after seven planned landings. [Walking controls](evidence/stair-corridor-20261121/walk-control/raw-check.json) · [Reference geometry at each motor tick](evidence/stair-corridor-20261121/tracked/motor-geometry.json) · [60-degree comparison](evidence/stair-corridor-20261121/ship60/report.json)

In two independently initialized segments, the route with local corrections supported all 19 ascent landings and all 21 descent landings. The robot stayed upright in both. Its left front calf struck the stair at 136.6 N on ascent. Stance slip peaked at 23.78 mm on ascent and 16.89 mm on descent against a 10 mm limit. [Segment measurements and replay](evidence/stair-corridor-20261121/local-repair/segments/summary.json)

With an additional left rear replant before the task and a correction through that leg's motors after the hold, the original 50-degree walking reference passed both the valve and walking criteria from the floor through the first transfer after the task. The leg lifted 51.47 mm and regained load on the same tread. Maximum stance slip was 9.968 mm, against a 10 mm limit. Two short runs produced the same raw file. On the revised walking reference, the left rear foot crossed the slip limit at 129.694 s with corridor feedback off and at 127.831 s with it on. All three trials used a single CPU thread for numerical libraries. [Controller settings and short replay](evidence/stair-corridor-20261121/replant/short-control/README.md) · [Matched transfer comparisons](evidence/stair-corridor-20261121/replant/transfer-comparison.json)

In two full 979.040 s runs on the revised route, the replant controller held the valve at 89.766–90.068 degrees for five seconds. The left rear foot struck the left front calf at 190.830 s with 575.24 N of force. The robot fell 51 ms later, having supported 24 of the 156 original landings and the one extra replant. It missed the platform turn and floor return. The two runs matched across all 34 shared arrays. The 976.240 s route remains the basis for reducing stance slip and calf contact while preserving the round trip. [Comparison of both routes](docs/stair-contact-mission.md#50에서-재디딤이-왕복에-미친-영향) · [Fall at normal speed](evidence/stair-corridor-20261121/replant/full/first/fall-follow.mp4) · [Full-run measurements](evidence/stair-corridor-20261121/replant/full/measurements.json)

A 129.750 s floor-start trial passed the rated two-pad valve operation. A 1.2-degree increase in the planned arm stroke kept the measured valve between 89.757 and 90.068 degrees throughout the five-second hold. Maximum foot displacement during manipulation was 4.937 mm. The left rear foot accumulated 10 mm of material slip at 111.768 s, which failed the walking criterion. Two independent runs produced identical raw recordings. [Valve and walking verdicts](evidence/stair-corridor-20261121/floor-valve/raw-check.json) · [Recording comparison](evidence/stair-corridor-20261121/floor-valve/same-source.json)

In the two 768 s continuous baseline runs, the RBQ-10 approached from the floor, turned the valve and lost lower-pad contact at 97.625 s. It met the support criterion at 27 of 156 scheduled landings and fell at 201.290 s before reaching the upper platform. Both independent runs produced identical 153,600-step recordings. The stair round trip and the rated two-pad manipulation each passed when evaluated separately. [Full video](evidence/stair-mission-20261121/full/first/full-trip.mp4) · [Contact-loss clip](evidence/stair-mission-20261121/full/first/pad-loss.mp4) · [Load heatmap](evidence/stair-mission-20261121/full/first/full-trip.heatmap.html) · [Independent audit](evidence/stair-mission-20261121/audit/final-review.json)

- Go2 with D1 or Z1 cannot close it: no placement out of 96. With Z1 the limit is foot friction times body weight (about 83 N).
- The static force model for Rainbow Robotics RBQ-10 with its RB1 arm reaches the required force throughout the sampled valve stroke in 74 of 96 placements at 50 degrees and 37 at 60 degrees, with a force bound of 201 N. With lower per-joint arm limits from the LIMS-EX arm model it reaches the requirement in 73 and 46 placements.
- Quasi-static stair climbing is infeasible for Go2, so RBQ-10 learns to climb with RL (mjlab, PPO, 2,048 robots, a 10-level curriculum of closed and open-riser stairs). After 9,000 iterations, under a 0.6 m/s forward command, it climbs 13 cm closed steps (98% of robots, 1.4 m of height) and 15 cm closed steps (74%), climbs and descends 11 cm open-riser steps (96% and 94%), and descends closed steps up to 11 cm. Steeper descents and open-riser steps of 13 cm or more still fail, so the 50 to 60 degree ship stair (19 cm steps) is not reached yet. Failure cases are kept as images and video in `evidence/t1-train/failures/`.
- The frozen version 7 policy also runs on native MuJoCo 4.0 CPU. Matched evaluations in 3.5 and 4.0 reproduce stalling on descents from level 6. [CPU evaluation and physics probes](docs/stair-policy-sim2sim.md)
- Version 8 uses a smaller termination penalty. An intermediate checkpoint descends roughly 13 cm steps in 5 of 6 native CPU trials for each of the closed and open-riser stair types. The final checkpoint reaches 2 of 6 on closed stairs and 0 of 6 on open stairs. Both versions stop during ascent on the 50-degree ship stair with 19 cm steps. Dynamic valve operation follows a successful stair round trip. [Matched stair evaluation and failure evidence](docs/stair-v8-training.md)
- On the 50-degree stair with 19 cm steps, a single 736.0 s CPU replay climbs from the floor, turns 179.91 degrees on the upper landing, turns back to face uphill, and descends backward to a stable stop on the floor. It verifies 156 landings with peak torque at 60.3% of the model limit and a maximum base tracking error of 24.0 mm. The robot returns within 28.2 mm of its starting position without overturn, torque saturation, or non-foot contact. [Contact replay and support loads](docs/stair-transfer-50deg.md)
- On the same staircase, a separate MuJoCo replay with an ideal pin grip closes a passive valve against 10 N m, holds it at 90 degrees for 5 seconds, and keeps base motion to 5.25 mm and foot slip to 4.44 mm. [Valve replay and stability measurements](docs/stair-valve-50deg.md)
- With the coupled RB1 fingers and physical pad contact, the robot holds both pads against a 1 N m valve for 0.36 s and turns it 20.42 degrees. Axial slip peaks at 0.39 mm. In the open-hand control, the valve moves 38.35 degrees and never registers a two-pad grasp. [Low-load traces and controls](evidence/stair-mission-20261121/low-grip/results.json)
- In a continuous replay from the floor, the coupled fingers turn the 10 N m valve to 90.063 degrees. All 16 angle bins from 5 to 85 degrees contain loaded rotation. The first failure occurs at 97.625 s, when one pad has carried less than 1 N for 25 ms. The maximum interruption reaches 145 ms against a 20 ms limit. The angle also leaves the permitted band during the hold and after release. [Raw verdict](evidence/stair-mission-20261121/conditions/physical-a/nominal/through-task/result.json) · [Contact-loss video](evidence/stair-mission-20261121/conditions/physical-a/nominal/through-task/contact-loss.mp4)
- With the open valve installed, the 50-degree floor approach reaches the manipulation stance after 89.6 s. The force at the left rear foot peaks at 559.3 N. At 60 degrees and the same 19 cm rise, the walking planner first exceeds its body-clearance tolerance at 13.6 s. [Approach video and peak checks](evidence/stair-mission-20261121/floor-approach/approach-sync.verify.json) · [Stair geometry trials](evidence/stair-mission-20261121/conditions/v2/planner-results.json)
- With the earlier controller, six of 14 physical runs passed the rated valve criteria through the next transfer. With the additional replant and corridor feedback, all 14 missed both the valve and walking criteria. The 60-degree stair and two alternative step heights failed during planning. All 14 physical runs kept the same pass/fail classification when repeated with the default CPU thread settings. [Replant conditions and first failure frames](evidence/stair-corridor-20261121/conditions-replant/RESULTS.md) · [Thread comparison](evidence/stair-corridor-20261121/conditions-replant/COMPARISON.md) · [Earlier conditions](evidence/stair-corridor-20261121/conditions-tracked/RESULTS.md)
- A 1 ms trial from the floor with 5 ms motor commands and a 0.5 mm jaw offset maintains bilateral contact throughout loaded rotation. The valve settles at 90.000 degrees after release. The hold starts at 89.050 degrees and foot displacement reaches 5.107 mm, outside the rated-task limits. [129.5 s continuous replay](evidence/stair-mission-20261121/floor-grip-refinement/raw-check.json) · [Time-step comparison from the manipulation stance](evidence/stair-mission-20261121/grip-c/results.json)
- Starting from the manipulation stance, foot-position feedback through the leg motors and a 9 s rotation command complete the physical two-pad task twice at a 1 ms physics step. During the 5 s hold the valve stays at 90.066–90.068 degrees, foot displacement peaks at 4.981 mm, and the final angle after release is 90.001 degrees. The 5 ms sensitivity loses pad contact for 130 ms. [Inputs, raw traces and reproduction](evidence/stair-mission-20261121/grip-refinement/RESULTS.md)
- With leg feedback and 4 s of settling, the floor-start trial held the valve at 89.792–90.068 degrees for 5 s. The left front foot moved 5.329 mm against a 5 mm limit. The matched 2 s settling trial kept foot displacement to 4.972 mm and entered the hold at 89.413 degrees. In the full 773.250 s trial with 4 s settling, the body contacted the released lever at 137.554 s and the robot fell at 181.259 s. It met the support requirement at 25 of 156 scheduled landings. [Matched settling trials](evidence/stair-mission-20261121/stance-feedback/conditions.json) · [Full replay and reconstruction](evidence/stair-mission-20261121/stance-feedback/inputs.json)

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
python -m go2_wall.transition --out evidence/<run-id>
python -m go2_wall.lever --plan evidence/s6-transition/plan.json --out evidence/<run-id> --pitch 40
python tools/run_conditions.py evidence/s6-transition/plan.json evidence/<run-id>
python -m go2_wall.loads --mission evidence/<run-id>/mission.npz
python tools/render_mission.py evidence/<run-id> evidence/<run-id>/mission.mp4 [--heat]
python tools/load_heatmap.py evidence/<run-id> evidence/<run-id>/heatmap.html
python tools/integrator_study.py evidence/<run-id>
python tools/free_rotation_order.py evidence/<run-id>/free_rotation.json
python -m go2_wall.stairs --out evidence/<run-id> --arm <d1|z1|rb1>
python -m go2_wall.valve_arc --out evidence/<run-id> --arm <d1|z1|rb1> --slope 50 --gap 3
python tools/replay_stair_mission.py <new-run-dir> --walk evidence/stair-mission-20261121/full/walk50.npz --extent through-task --timestep 0.001 --motion-seconds 9 --jaw-load-bias-m 0.0005 --stance-spring-gain-n-per-m 2500 --extra-settle-seconds 2
```

## Layout

- `configs/d1_parameters.json`: arm, bracket, and lever parameters, each graded by evidence
- `docs/parameters.md`: how missing arm data is estimated
- `docs/first-results.md`: load and reach results on the stock mount
- `docs/front-mount-results.md`: load and reach results on the front bracket
- `docs/train-throughput.md`: RL training throughput on an RTX 3060
- `docs/stand-up-results.md`: climbing onto the wall and back
- `docs/lever-results.md`: lever operation
- `docs/conditions-results.md`: friction, wall, lever, and mass conditions
- `docs/loads-results.md`: joint and link loads, bracket stress, video
- `docs/integrator-accuracy.md`: load error by integrator and timestep, MuJoCo 4.0 and 3.5 RK4 order
- `docs/stairs-feasibility.md`: quasi-static ship stair climbing map
- `docs/valve-capacity.md`: valve force on the stair for Go2+D1, Go2+Z1, and RBQ-10+RB1
- `src/go2_wall/`: model builder (Go2+D1, Go2+Z1, RBQ-10+RB1), static solver, pose search, physics hold, transition planner and controller, lever task, load analysis, ship stair, valve stroke
- `train/`: RBQ-10+RB1 stair task for `unitree_rl_mjlab`, per-level evaluation, checkpoint snapshots, contact and reward diagnostics
- `evidence/`: generated results
