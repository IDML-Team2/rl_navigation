# training – RL navigation policy

Plain Python, no ROS. Runs in the Docker container (`rl_cd`) or in any venv:

```bash
python3 -m venv .venv && .venv/bin/pip install -r requirements.txt
```

## What the policy learns

A local controller: from 24 lidar sectors, the goal (distance, angle in the robot frame)
and its current velocity, output forward speed (0 … 0.18 m/s) and turn rate (±0.9 rad/s).
On the robot the "goal" is a point 0.6 m ahead on Nav2's global path.

The definition lives in [`imdl_rl_nav/core.py`](../imdl_nav_ws/src/imdl_rl_nav/imdl_rl_nav/core.py)
and is imported by both the simulator and the ROS node. Change it → retrain.

## Files

| File | |
| --- | --- |
| `rl_nav_sim/env.py` | Gymnasium env: unicycle robot, raycast lidar, random start/goal/obstacles, reward |
| `rl_nav_sim/grid_map.py` | loads map_saver `.yaml/.pgm`, or a generated `arena:WxH` |
| `configs/*.yaml` | one file per experiment (map, PPO settings) |
| `train.py` | PPO (Stable-Baselines3) → `runs/<name>_seed<n>/model.zip` + `policy.npz` |
| `eval.py` | fixed-seed evaluation of a `.npz` policy or a baseline (`random`, `heading`) |
| `export_policy.py` | `model.zip` → `policy.npz` (numpy weights the robot runs) |
| `maps/` | our SLAM map(s) |
| `tests/` | `python -m pytest tests` |

## Recommended order

1. `python train.py` – empty 4×4 m arena with random discs. Watch `tensorboard --logdir runs`.
2. `python eval.py runs/arena_ppo_seed0/policy.npz --plot eval.png` – compare with `python eval.py heading`.
3. `python train.py --config configs/my_map.yaml --init runs/arena_ppo_seed0/model.zip` – fine-tune on our room.
4. Repeat with `--seed 1`, `--seed 2`: one lucky seed is no result.
5. Copy the best `policy.npz` to `../imdl_nav_ws/src/imdl_rl_nav/policies/`, `nav_build`,
   test with `controller:=rl` – first with the robot lifted / slow, then on the floor.
6. Compare RL vs `controller:=rpp` on the same `waypoints.yaml` (success rate, time, collisions).
