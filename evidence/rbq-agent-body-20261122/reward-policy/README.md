# Reward-trained residual policy

This auxiliary CPU study asks whether rollout-return optimization finds useful
authority for the frozen checkpoint-9100 actor when an expert trajectory and
measured-state contact controller are available. It does not change the actor,
scene, motor limits, mission endpoint or 10 N m passive valve.

The policy has three learned scalars. Two map measured body tracking error to a
contact-feedback authority, and one sets the checkpoint-9100 leg-torque
authority. CEM used three generations of eight candidates, three development
starts and an exact 20 s physical rollout return. The fixed seed was 20261122.
The training consumed 72 episodes in 414.27 wall seconds on CPU.

## Development result

The frozen parameters are `[0.7173154614, -1.9024451180, -4.4043169076]`.
They use about 67.4% mean contact-feedback authority and 0.302% mean PPO
authority over the three 127.75 s development runs.

| Variant | Work stance | Proxy full mission | Strict full mission | Collision |
| --- | ---: | ---: | ---: | ---: |
| Learned residual | 3/3 | 3/3 | 0/3 | 0/3 |
| Learned residual with PPO removed | 3/3 | 3/3 | 3/3 | 0/3 |
| Fixed 100% contact feedback | 3/3 | 3/3 | 3/3 | 0/3 |
| Initial untrained policy | 0/3 | 0/3 | not applicable | 2/3 |
| Expert torque without contact feedback | 1/3 | 1/3 | not rescored | 2/3 |
| Learned PPO authority with contact feedback removed | 0/3 | 0/3 | not applicable | 3/3 |

The proxy endpoint only checked maximum valve travel. The independent strict
judge found that the learned policy's small PPO contribution let the hold angle
fall to 89.7405--89.7406 degrees, just outside the fixed 90 +/- 0.25 degree
band. Removing PPO passed all three strict development runs. Therefore this
development set supports learned reduction of model-based assistance, but does
not support a beneficial checkpoint-9100 contribution.

The 12-case reward-policy holdout was generated before these outcomes were
read. Its public canonical commitment is in `protocol.json`; its contents stay
outside this evidence directory. Code, reward, parameters, comparisons and
thresholds are frozen before that set is evaluated.

## Sources

- `training.json` contains every sampled parameter, per-rollout return and the
  selected frozen parameter vector.
- `development-evaluation.json` contains paired endpoint and authority data.
- `development-strict/` contains the independent full physical verdict for the
  learned, no-PPO and fixed-contact successful trajectories.
- `train/rbq_reward_residual.py` is the learner and evaluator.
- `tests/test_rbq_reward_residual.py` freezes the policy and study contract.
