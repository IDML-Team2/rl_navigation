# training – RL navigation policy

Plain Python, no ROS. Runs in the Docker container (`rl_cd`) or in any venv:

```bash
python3 -m venv .venv && .venv/bin/pip install -r requirements.txt
```

## What the policy learns

A local controller: from 24 sectors (up to 2 m; closest of lidar and RealSense camera, see
[docs/KAMERA.md](../docs/KAMERA.md)), the goal (distance, angle in the robot frame)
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
| `watch.py` | live window: watch a policy drive (also the newest checkpoint while training runs) |
| `export_policy.py` | `model.zip` → `policy.npz` (numpy weights the robot runs) |
| `maps/` | our SLAM map(s) |
| `tests/` | `python -m pytest tests` |

## Our enclosure: `configs/gehege.yaml`

Create3 (35 cm diameter, lidar in the center) in the 1.6 × 1.6 m enclosure. Every episode: the
generated 1.6 m box or the real `my_map`, **always 2 objects** of 16–25 cm diameter, in 60 % of
the episodes one of them stands between start and goal. Layouts where the goal is cut off are drawn again.

**Safety rule** (`core.apply_safety`, the same code in the simulator and in the ROS node): if a lidar
reading in front (±45°) is closer than **0.28 m** (from the robot center), the robot cannot drive
forward. It can only turn – so the policy has to learn to turn away and go around.

```bash
python train.py --config configs/gehege.yaml            # ~20 min, prints test results every 100k steps
python train.py --config configs/gehege.yaml --seed 1   # repeat: one lucky seed is no result
python eval.py runs/gehege_ppo_seed0/policy.npz --config configs/gehege.yaml --plot eval.png
python eval.py heading --config configs/gehege.yaml     # hand-written baseline to beat
```

## Watching it learn

`train.py` tests the policy on 100 fixed drives every 100k steps (`runs/<run>/progress.csv`) and
saves it (`checkpoints/policy_<steps>.npz`, step 0 = untrained). `watch.py` shows both:

```bash
rl_watch runs/gehege_ppo_seed0 --follow      # while training: always the newest policy + learning curve
rl_watch runs/gehege_ppo_seed0 --compare     # untrained (left) vs trained (right) on the same task
rl_watch runs/gehege_ppo_seed0 --compare --save compare.gif --episodes 6     # as a file
rl_watch heading --config configs/gehege.yaml                                # the baseline
```

Dark disc with white nose = robot, blue rays = the 24 lidar sectors, wedge in front = the 0.28 m
safety zone (red = too close, turning only), orange = objects, green rings = goal. Run it in a
second container shell (`./run.sh` again). `--speed 6` = faster, close the window to stop.
`rl_tensorboard` shows the raw PPO curves.

## Recommended order

1. `python train.py --config configs/gehege.yaml`, watch with `rl_watch ... --follow`.
2. `python eval.py runs/gehege_ppo_seed0/policy.npz --config configs/gehege.yaml --plot eval.png` –
   compare with `python eval.py heading --config configs/gehege.yaml`.
3. Repeat with `--seed 1`, `--seed 2`.
4. Copy the best `policy.npz` to `../imdl_nav_ws/src/imdl_rl_nav/policies/`, `nav_build`,
   test with `controller:=rl` – slowly first, hand near the stop.
5. Compare RL vs `controller:=rpp` on the same `waypoints.yaml` (success rate, time, collisions).

`configs/default.yaml` (empty 4 × 4 m arena) and `configs/my_map.yaml` are simpler exercises.
Policies trained with another rule distance (other `core.SPEC`) are refused when loaded: retrain.
