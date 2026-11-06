# IMDL – SLAM and Navigation with Create3, Jetson and RPLidar

Build a map of a room with SLAM and let the robot drive to coordinates on it.

## Start here

1. Read **[TUTORIAL_SLAM_NAVIGATION.md](TUTORIAL_SLAM_NAVIGATION.md)** – it explains
   everything step by step. Begin with the section
   **"Before you start: install the required software"**.
2. The ROS 2 workspace is in **[imdl_nav_ws/](imdl_nav_ws/)**
   (see [imdl_nav_ws/README.md](imdl_nav_ws/README.md)).
3. When you know the tutorial, chapter 15 ("Quick reference") lists all commands.

## What is in this folder?

| Folder / file | Content |
| --- | --- |
| `TUTORIAL_SLAM_NAVIGATION.md` | the tutorial |
| `imdl_nav_ws/` | the ROS 2 workspace: package `imdl_nav` with launch files, nodes, configuration |
| `imdl_nav_ws/notebooks/` | Jupyter notebooks to explore laser scans, maps and poses |
| `docker/` | **only** for PCs **without** ROS 2 Humble: a container with everything installed |

Tip: Markdown files (`.md`) are easiest to read in VS Code (*Open Preview*,
Ctrl+Shift+V) or on any Git website.


##Für Pc

1.
cd ~/imdl_slam_nav/docker
export ROS_DOMAIN_ID=2
./run.sh

2.

nav_build
ros2 launch imdl_nav rviz.launch.py
