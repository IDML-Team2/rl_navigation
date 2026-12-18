# rl_navigation – SLAM, Nav2 and Reinforcement-Learning Navigation (Create3, Jetson, RPLidar)

Milestone 1 (from [imdl_slam_nav](https://github.com/IDML-Team2/imdl_slam_nav)): build a map with
SLAM and let the robot drive to coordinates on it.
Milestone 2: the robot follows Nav2's path with a **trained RL policy** instead of the classic controller.

## Structure

| Folder / file | Content |
| --- | --- |
| `imdl_nav_ws/src/imdl_nav/` | Milestone 1 package: launch files, SLAM, AMCL, Nav2 config, `go_to`, `waypoints` |
| `imdl_nav_ws/src/imdl_rl_nav/` | RL controller node + `core.py` (observation/action, shared with training) + `policies/` |
| `training/` | 2D simulator on the SLAM map, PPO training, evaluation – plain Python, no ROS needed |
| `imdl_nav_ws/notebooks/` | Jupyter notebooks to explore laser scans, maps and poses |
| `docker/` | ROS 2 Humble container for the PC (incl. PyTorch / Stable-Baselines3); repo mounted at `/rl_navigation` |
| `TUTORIAL_SLAM_NAVIGATION.md` | full step-by-step explanations (Milestone 1) |

**Driving in the enclosure with the floor marks: [docs/BEDIENUNG.md](docs/BEDIENUNG.md).**

**RealSense camera next to the lidar (setup, checks, training): [docs/KAMERA.md](docs/KAMERA.md).**

**To run SLAM and navigation with the robot, follow
[imdl_nav_ws/README.md](imdl_nav_ws/README.md).**

## How RL is plugged into Nav2

```
waypoints / go_to ──> bt_navigator ──> planner_server ──> /plan ─────────────┐
                           │                                                  ▼
                           └──> controller_server (RPP) ──> cmd_vel_rpp   rl_controller ──> cmd_vel_nav
                                 (goal + progress checking;   (only "Nav2 is   (policy on /scan +  │
                                  its commands are discarded)  following" signal) /camera_scan, AMCL ▼
                                                                                  velocity_smoother ──> /<ns>/cmd_vel
```

Map, AMCL, global planner, behavior tree, recoveries and goal checking stay Nav2.
Switch with one launch argument – the classic controller is always the fallback:

```bash
ros2 launch imdl_nav navigation.launch.py map:=$HOME/maps/my_map.yaml                  # Nav2 RPP
ros2 launch imdl_nav navigation.launch.py map:=$HOME/maps/my_map.yaml controller:=rl   # RL policy
ros2 run imdl_nav waypoints                                                            # A -> B -> ...
```

## Workflow

```bash
cd docker && ./run.sh --build          # once (or after Dockerfile changes)
nav_build                              # in the container: builds imdl_nav + imdl_rl_nav

rl_cd                                  # -> /rl_navigation/training, see training/README.md
python -m pytest tests                 # few seconds
python train.py                        # empty arena first
python eval.py runs/arena_ppo_seed0/policy.npz --plot eval.png
python eval.py heading                 # baseline to beat
cp runs/<run>/policy.npz ../imdl_nav_ws/src/imdl_rl_nav/policies/policy.npz && nav_build
```
# Watch Training 

```bash 
rl_cd
rl_watch runs/gehege_ppo_seed0 --follow
```

## Am echten Roboter von A nach B 

1. Policy bereitstellen 

cp training/runs/gehege_ppo_seed0/policy.npz imdl_nav_ws/src/imdl_rl_nav/policies/policy.npz
nav_build        # im Container

2.Starten 

# Jetson
ros2 launch imdl_nav robot.launch.py
# PC, Terminal 1
ros2 launch imdl_nav rviz.launch.py
# PC, Terminal 2 – mit der RL-Policy
ros2 launch imdl_nav navigation.launch.py map:=$HOME/maps/my_map.yaml controller:=rl

3. Ziel eingeben im dritten Terminal

ros2 run imdl_nav go_to 0.3 0.3 90        # x [m], y [m], Blickrichtung [Grad]
ros2 run imdl_nav go_to -0.3 -0.3 0       # zurück
