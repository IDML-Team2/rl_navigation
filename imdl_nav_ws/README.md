# imdl_nav_ws – teaching workspace: build a map and drive to coordinates

A deliberately small ROS 2 workspace for the IMDL course. It contains exactly
what you need to use **Create3 + Jetson + RPLidar** to

1. build a map with SLAM, and
2. let the robot drive to coordinates on that map.

One package (`imdl_nav`), four launch files, two own nodes, two small programs
for sending goals. Everything is explained in detail in the tutorial
[TUTORIAL_SLAM_NAVIGATION.md](../TUTORIAL_SLAM_NAVIGATION.md).

---

## Before you start: install the required software

> **Important:** even if **ROS 2 Humble is already installed**, a few packages
> are usually **missing** (Nav2, `colcon`, the Create3 message types, Jupyter).
> Install them **once** (needs internet and the `sudo` password).

**On every PC** (Ubuntu 22.04 with ROS 2 Humble; not needed with Docker):

```bash
sudo apt update
sudo apt install ros-humble-navigation2 ros-humble-irobot-create-msgs \
                 ros-humble-irobot-create-description ros-humble-robot-state-publisher \
                 ros-humble-teleop-twist-keyboard ros-humble-tf2-tools \
                 ros-humble-rqt-graph ros-humble-rviz2 ros-humble-rmw-fastrtps-cpp \
                 python3-colcon-common-extensions python3-numpy python3-yaml \
                 jupyter-notebook python3-matplotlib git rsync
```

**On the Jetson** (ROS 2 Humble is already installed there):

```bash
sudo apt update
sudo apt install ros-humble-slam-toolbox ros-humble-teleop-twist-keyboard \
                 python3-colcon-common-extensions python3-vcstool git rsync
```

The lidar driver `sllidar_ros2` is built from source on the Jetson (see
"Setup on the Jetson"). What each package is for and how to check the
installation: tutorial, section
["Before you start"](../TUTORIAL_SLAM_NAVIGATION.md#before-you-start-install-the-required-software).

---

## What's inside?

```
imdl_nav_ws/                           ← the workspace (the folder colcon builds)
├── README.md                          ← this file
├── jetson.repos                       ← source of the lidar driver (Jetson only)
├── notebooks/                         ← Jupyter notebooks to explore scans, maps, poses (PC)
└── src/                               ← source code. colcon looks for packages here.
    └── imdl_nav/                      ← our only package
        ├── package.xml                ← name, version, dependencies
        ├── setup.py                   ← what gets installed + command names
        ├── setup.cfg                  ← where the commands are installed
        ├── resource/imdl_nav          ← empty marker file: "this is a ROS package"
        ├── imdl_nav/                  ← Python code
        │   ├── odom_to_tf.py          ← node: /Team1/odom → TF odom→base_link   (Jetson)
        │   ├── scan_restamper.py      ← node: /scan_raw   → /scan               (Jetson)
        │   ├── nav_client.py          ← Nav2 action client (used by the two below)
        │   ├── go_to.py               ← program: drive to one coordinate        (PC)
        │   └── waypoints.py           ← program: drive to points from a YAML    (PC)
        ├── launch/
        │   ├── robot.launch.py        ← JETSON: lidar + time stamps + odom TF + lidar TF (robot.yaml)
        │   ├── mapping.launch.py      ← JETSON: robot.launch.py + slam_toolbox
        │   ├── navigation.launch.py   ← PC: load map + AMCL + Nav2 (robot size from robot.yaml)
        │   └── rviz.launch.py         ← PC: RViz with a ready-made view + 3D robot model
        ├── behavior_trees/navigate.xml ← PC: how Nav2 combines planning, driving, recovery
        ├── config/
        │   ├── slam_toolbox.yaml      ← SLAM parameters
        │   ├── robot.yaml             ← YOUR ROBOT: namespace + geometry in cm (lidar, size)
        │   ├── nav2.yaml              ← AMCL and Nav2 parameters (commented in detail)
        │   └── waypoints.yaml         ← example points for "waypoints"
        └── rviz/imdl_nav.rviz         ← RViz view
```

After building, three more folders appear that you **never edit by hand**:

| Folder | Content |
| --- | --- |
| `build/` | intermediate files of colcon |
| `install/` | the "installed" package. `source install/setup.bash` makes it visible to `ros2 run` / `ros2 launch`. |
| `log/` | build logs |

---

## What runs where?

| | Jetson (on the robot) | PC / laptop |
| --- | --- | --- |
| **Mapping** | `ros2 launch imdl_nav mapping.launch.py` | `ros2 launch imdl_nav rviz.launch.py`<br>teleop<br>`map_saver_cli` |
| **Navigation** | `ros2 launch imdl_nav robot.launch.py` | `ros2 launch imdl_nav rviz.launch.py`<br>`ros2 launch imdl_nav navigation.launch.py`<br>`ros2 run imdl_nav go_to X Y YAW` |

Rule of thumb: **everything about the robot's body** (sensors, odometry, where
the lidar is mounted) runs on the **Jetson**. **The "thinking"** (loading the
map, localizing, planning) runs on the **PC**. Only SLAM runs on the Jetson
during mapping, because it works directly on the sensor data.

The workspace is the **same** on both computers. Each computer only starts the
launch files meant for it.

---

## Setup on the PC

You need ROS 2 **Humble** on the PC – the same version as on the Jetson and the
Create3. There are two ways:

| | Option A: ROS 2 Humble installed directly | Option B: Docker container |
| --- | --- | --- |
| For whom | PCs with Ubuntu 22.04 and ROS 2 Humble already installed (e.g. the student PCs) | PCs with another Ubuntu / ROS version |
| Workspace location | e.g. `~/imdl_nav_ws` | `~/imdl_slam_nav/imdl_nav_ws` (mounted as `/nav_ws`) |
| Build command | `colcon build --symlink-install --packages-select imdl_nav` | `nav_build` |

Everything after the setup is identical for both options.

### Option A: ROS 2 Humble installed directly (no Docker)

**1. Install the packages** (once; see "Before you start"):

```bash
sudo apt update
sudo apt install ros-humble-navigation2 ros-humble-irobot-create-msgs \
                 ros-humble-irobot-create-description ros-humble-robot-state-publisher \
                 ros-humble-teleop-twist-keyboard ros-humble-tf2-tools \
                 ros-humble-rqt-graph ros-humble-rviz2 ros-humble-rmw-fastrtps-cpp \
                 python3-colcon-common-extensions python3-numpy python3-yaml \
                 jupyter-notebook python3-matplotlib git rsync
```

**2. Network settings** (once; must match the Jetson and the Create3):

```bash
echo 'source /opt/ros/humble/setup.bash' >> ~/.bashrc
echo 'export ROS_DOMAIN_ID=1' >> ~/.bashrc         # your team's domain ID
echo 'export RMW_IMPLEMENTATION=rmw_fastrtps_cpp' >> ~/.bashrc
source ~/.bashrc
```

**3. Put the workspace into your home folder** (copy the `imdl_nav_ws` folder
from the course ZIP or a USB stick to `~/imdl_nav_ws`) and build it:

```bash
cd ~/imdl_nav_ws
colcon build --symlink-install --packages-select imdl_nav
echo 'source ~/imdl_nav_ws/install/setup.bash' >> ~/.bashrc
source ~/.bashrc
mkdir -p ~/maps                          # maps will be saved here
```

`--packages-select imdl_nav` builds only our package. The lidar driver (if it
is in `src/`) is only needed on the Jetson.

### Option B: Docker container

The Docker container binds the folder `imdl_nav_ws/` as `/nav_ws` (see
[docker/run.sh](../docker/run.sh)) and `~/maps` as `/root/maps`. All laptop
packages are already installed in the [Dockerfile](../docker/Dockerfile).
If the container is already running, close all container terminals first so
it restarts with the new folder.

```bash
cd ~/imdl_slam_nav/docker && ./run.sh
nav_build            # inside the container: builds imdl_nav and sources it
```

Every new container shell sources the workspace automatically.

### For both options

You need to build only once and after adding **new** files. Changes to existing
Python, launch or YAML files take effect immediately (`--symlink-install`).

Check:

```bash
ros2 pkg executables imdl_nav        # odom_to_tf, scan_restamper, go_to, waypoints
ros2 topic list | grep Team1         # can you see the Create3?
```

---

## Setup on the Jetson

### What does the Jetson need?

| What | Why | Check |
| --- | --- | --- |
| Ubuntu 22.04 + **ROS 2 Humble** (already installed) | same ROS version as Create3 and PC | `echo $ROS_DISTRO` → `humble` |
| `ROS_DOMAIN_ID=1` | same domain as Create3 and PC | `echo $ROS_DOMAIN_ID` |
| `RMW_IMPLEMENTATION=rmw_fastrtps_cpp` | same DDS implementation as the Create3 | `echo $RMW_IMPLEMENTATION` |
| **slam_toolbox** | SLAM during mapping | `ros2 pkg prefix slam_toolbox` |
| **sllidar_ros2** (built from source) | lidar driver | `ros2 pkg prefix sllidar_ros2` |
| **teleop_twist_keyboard** | driving by keyboard | `ros2 pkg prefix teleop_twist_keyboard` |
| access to `/dev/ttyUSB0` | reading the lidar | `ls -l /dev/ttyUSB0`, user in group `dialout` |
| synchronized clock | time stamps must match between Jetson and PC | `timedatectl` → `System clock synchronized: yes` |

The Jetson needs **no** Nav2 and **no** RViz.

### How do you work on the Jetson?

| Way | How | Good for |
| --- | --- | --- |
| **Screen, mouse and keyboard** | plug them into the Jetson, open a terminal on its desktop | setup, building, first tests while the robot stands still |
| **SSH from the PC** | `ssh JETSON_USER@JETSON_IP` in a PC terminal | everything while the robot drives (no cables) |

`JETSON_USER@JETSON_IP`: replace with your values, e.g. `nano@10.23.64.181`
(no brackets). On the Jetson, `whoami` shows the user and `hostname -I` the IP.
The Jetson's name also works: `nano@nano-team1-desktop.local`.

Both are equivalent: whenever this guide says "on the Jetson", type the command
in a terminal on the Jetson's desktop **or** in an SSH terminal. Programs that
you start in a terminal on the Jetson's desktop keep running when you unplug
the screen and keyboard afterwards.

### Step by step

**1. Install packages** (on the Jetson; needs internet; see "Before you start"):

```bash
sudo apt update
sudo apt install ros-humble-slam-toolbox ros-humble-teleop-twist-keyboard \
                 python3-colcon-common-extensions python3-vcstool git rsync
```

**2. Network settings** (once):

```bash
echo 'export ROS_DOMAIN_ID=1' >> ~/.bashrc         # your team's domain ID
echo 'export RMW_IMPLEMENTATION=rmw_fastrtps_cpp' >> ~/.bashrc
```

**3. Allow access to the lidar** (then log out and in again):

```bash
sudo usermod -aG dialout $USER
```

**4. Copy the workspace to the Jetson.** Two ways:

*Way 1 – USB stick:*

1. On the PC: if the Jetson has **no internet**, first download the lidar
   driver into the workspace:
   ```bash
   git clone https://github.com/Slamtec/sllidar_ros2.git ~/imdl_nav_ws/src/sllidar_ros2
   ```
2. Copy the folder `imdl_nav_ws` to the USB stick, but **without** the folders
   `build`, `install` and `log` (they belong to the PC and do not work on the
   Jetson).
3. On the Jetson: plug in the stick and copy the folder to the home folder,
   with the file manager or in a terminal:
   ```bash
   cp -r /media/$USER/<STICK_NAME>/imdl_nav_ws ~/
   rm -rf ~/imdl_nav_ws/build ~/imdl_nav_ws/install ~/imdl_nav_ws/log   # in case they were copied
   ```

*Way 2 – over the network* (on the PC, not inside Docker):

```bash
rsync -av --exclude build --exclude install --exclude log \
      ~/imdl_nav_ws/ JETSON_USER@JETSON_IP:~/imdl_nav_ws/
```

When is it done? `rsync` lists every copied file (`-v`) and ends with a summary
like `sent 48,213 bytes  received 412 bytes ...` / `total size is ...` – then
your prompt comes back. Check the result with `echo $?`: `0` means everything
was copied, any other number means an error (look for lines with
`rsync error:`). The first time, it asks for the Jetson's password like `ssh`.
Next time it only copies files that changed, so it finishes much faster.

(Docker users: the source folder is `~/imdl_slam_nav/imdl_nav_ws/`.)

Use the same way later to bring changes to the Jetson.

**5. Get the lidar driver and build** (on the Jetson):

```bash
cd ~/imdl_nav_ws
vcs import src < jetson.repos           # downloads sllidar_ros2 (skip if you copied it via USB)
colcon build --symlink-install          # takes 1–3 minutes the first time (C++ driver)
echo 'source ~/imdl_nav_ws/install/setup.bash' >> ~/.bashrc
source ~/.bashrc
```

Many `warning:` lines from the lidar driver and `1 package had stderr output:
sllidar_ros2` are normal. What counts: `Summary: 2 packages finished`.

> If `~/.bashrc` already sources another workspace (e.g. a project workspace),
> that is no problem: the package names do not overlap. Only `sllidar_ros2`
> then exists twice; the one from the workspace sourced last is used.

**6. Check:**

```bash
ros2 pkg executables imdl_nav           # odom_to_tf, scan_restamper, go_to, waypoints
ros2 pkg prefix sllidar_ros2            # must print a path
ros2 topic list | grep Team1            # can you see the Create3?
```

### The Create3

The Create3 is configured through its web interface (robot IP address in a
browser, *Application → Configuration*). It must have: your team's ROS 2
namespace (e.g. `/Team1`), your team's domain ID (e.g. `1`), RMW
`rmw_fastrtps_cpp`. This is normally done already.

---

## Your team: domain ID and namespace

This guide uses `ROS_DOMAIN_ID=1` and the namespace `/Team1` as examples.
Every team has its own values; they must be the same on the Create3, the
Jetson and the PC. For e.g. team 2 (`2`, `/Team2`):

| Value | Where to change it |
| --- | --- |
| Domain ID | Create3 web interface; `export ROS_DOMAIN_ID=2` in `~/.bashrc` on the **Jetson** and the **PC** (Docker: in the PC's `~/.bashrc` outside the container, or `ROS_DOMAIN_ID=2 ./run.sh`). Then open new terminals and run `ros2 daemon stop`. |
| Namespace | Create3 web interface; `namespace: /Team2` in [config/robot.yaml](src/imdl_nav/config/robot.yaml) (Jetson **and** PC – all launch files read it); and in the commands you type (`-r cmd_vel:=/Team2/cmd_vel`, `/Team2/undock`, ...) |

Which namespace does the robot use? `ros2 topic list | grep odom` → e.g.
`/Team2/odom`. The launch files print the namespace they use
(`Robot namespace: /Team2 ...`). Details and a command to change the domain ID
in `~/.bashrc`: tutorial,
[section 6.1](../TUTORIAL_SLAM_NAVIGATION.md#61-your-teams-values).

---

## Your robot: `config/robot.yaml`

The robot is described in **one file**,
[config/robot.yaml](src/imdl_nav/config/robot.yaml): its **namespace** and its
geometry in **centimeters and degrees**, measured from the robot center
(`base_link` = middle between the drive wheels; x forward, y left):

```yaml
namespace: /Team1           # prefix of the Create3 topics (same as in its web interface)

lidar:
  x_cm: 0.0                 # lidar center in front of (+) / behind (-) the robot center
  y_cm: 0.0                 # left (+) / right (-)
  z_cm: 13.5                # height of the measuring plane
  yaw_deg: 0.0              # 0-degree direction of the lidar: 0 forward, 180 backward
  ignore_closer_than_cm: 12 # Nav2 ignores closer readings (they hit the robot itself)

robot:
  radius_cm: 17.1           # Create3: 34.2 cm diameter
  footprint_cm: []          # optional outline if add-ons stick out of the circle
  safety_margin_cm: 2       # added all around

navigation:
  inflation_cm: 23          # keep-away zone around obstacles (> radius + margin)
  cost_scaling_factor: 12   # larger = robot drives closer to obstacles
  path_keep_away: 1.0       # smaller = planner allows paths closer to obstacles
```

| Section | Read by | Turned into |
| --- | --- | --- |
| `namespace` | all launch files (Jetson and PC) | topics `<namespace>/odom` and `<namespace>/cmd_vel` |
| `lidar` | `robot.launch.py` / `mapping.launch.py` (Jetson) | static TF `base_link → laser` (m, rad) |
| `lidar` | `rviz.launch.py` (PC) | 3D robot model in RViz: lidar drawn at this position, red nose = 0-degree direction |
| `robot`, `navigation`, `lidar.ignore_closer_than_cm` | `navigation.launch.py` (PC) | Nav2 costmaps: `robot_radius` or `footprint`, `footprint_padding`, `inflation_radius`, `cost_scaling_factor`, `obstacle_min_range`; planner `cost_travel_multiplier`; AMCL `laser_min_range` |

- Keep the file **identical on the Jetson and the PC**.
- No rebuild needed after changes; restart the launch file. Both launch files
  print the values they use.
- Example – lidar 8 cm in front, 2 cm to the right, turned around:
  `x_cm: 8.0`, `y_cm: -2.0`, `yaw_deg: 180.0`.
- If parts of the robot stick out of the round body (seen from above), enter the
  outline as corner points in cm, e.g.
  `footprint_cm: [[22, 15], [22, -15], [-17, -15], [-17, 15]]`.
- With the default values the robot center stays ≥ 19 cm from walls, and gaps
  must be about 45 cm wide (2 × 19 cm + map cells). Whether the robot *fits*
  is decided by radius + `safety_margin_cm`; how *close* it likes to drive by
  `inflation_cm` and `cost_scaling_factor` (tutorial 6.5).

How to measure the values, why they matter and how to check them in RViz is
explained in the tutorial, sections 6.4 (lidar) and 6.5 (robot size).

---

## Usage (short version)

The detailed version with explanations is in the tutorial, chapters 7 and 10.

### Build a map

```bash
# Jetson, terminal 1
ros2 launch imdl_nav mapping.launch.py
# PC, terminal 1
ros2 launch imdl_nav rviz.launch.py
# PC, terminal 2 (or on the Jetson)
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=/Team1/cmd_vel
# PC, terminal 3, when the map is done (SLAM still running!)
ros2 run nav2_map_server map_saver_cli -f ~/maps/my_map --free 0.196
```

### Drive to coordinates

```bash
# Jetson (stop mapping.launch.py first!)
ros2 launch imdl_nav robot.launch.py
# PC, terminal 1 (if not open anymore)
ros2 launch imdl_nav rviz.launch.py
# PC, terminal 2 – robot is standing on the start mark
ros2 launch imdl_nav navigation.launch.py map:=$HOME/maps/my_map.yaml
# PC, terminal 3
ros2 run imdl_nav go_to 1.0 0.5 90          # x [m], y [m], heading [degrees]
ros2 run imdl_nav waypoints                 # points from config/waypoints.yaml
```

If the robot does not start on the mark:
`navigation.launch.py map:=... initial_x:=0.5 initial_y:=-0.2 initial_yaw:=90`
or use **2D Pose Estimate** in RViz.

### Launch arguments

| Launch file | Argument | Default | Meaning |
| --- | --- | --- | --- |
| `robot`, `mapping` | `namespace` | from `robot.yaml` | namespace of the Create3, e.g. `/Team2` (overrides `robot.yaml`) |
| | `serial_port` | `/dev/ttyUSB0` | USB port of the lidar |
| | `serial_baudrate` | `460800` | C1: 460800 · A1/A2M8: 115200 · A2M12/A3/S1: 256000 |
| | `robot_config` | `config/robot.yaml` | robot geometry file (lidar position) |
| `navigation` | `map` | `~/maps/my_map.yaml` | saved map |
| | `namespace` | from `robot.yaml` | namespace of the Create3, e.g. `/Team2` (overrides `robot.yaml`) |
| | `robot_config` | `config/robot.yaml` | robot geometry file (robot size) |
| | `initial_x`, `initial_y` | `0.0` | start position (m) |
| | `initial_yaw` | `0.0` | start heading (**degrees**) |

---

## Notebooks

The folder [notebooks/](notebooks/) contains three Jupyter notebooks for the PC:
laser scans and the lidar position, map files and reachable goals, poses and
sending goals from Python. They run with sample data (no robot needed) or live.

```bash
cd ~/imdl_nav_ws/notebooks
jupyter notebook          # Docker: nav_notebooks
```

Run the cells with **Shift + Enter**; `LIVE = False` (first code cell) uses the
sample data, `LIVE = True` the robot. Details:
[notebooks/README.md](notebooks/README.md) and tutorial
[section 6.7](../TUTORIAL_SLAM_NAVIGATION.md#67-using-the-notebooks).

---

## How is a ROS 2 Python package structured?

For `ros2 run imdl_nav odom_to_tf` to work, four files must fit together:

```
package.xml        <name>imdl_nav</name>                   ← package name for ros2 run / ros2 launch
setup.py           'odom_to_tf = imdl_nav.odom_to_tf:main'  ← command name = file:function
setup.cfg          install_scripts=$base/lib/imdl_nav      ← where ros2 run looks for commands
resource/imdl_nav  (empty)                                 ← marker for the ROS package index
```

`setup.py` also installs `launch/`, `config/` and `rviz/` to
`install/imdl_nav/share/imdl_nav/`. The launch files find their YAML files
there via `get_package_share_directory('imdl_nav')`.

### A node from the inside

All our nodes have the same shape (example: [odom_to_tf.py](src/imdl_nav/imdl_nav/odom_to_tf.py)):

```python
class OdomToTf(Node):                       # 1. class inherits from rclpy.node.Node
    def __init__(self):
        super().__init__('odom_to_tf')      # 2. node name (shown by ros2 node list)
        topic = self.declare_parameter('odom_topic', '/Team1/odom').value   # 3. parameter
        self.tf_broadcaster = TransformBroadcaster(self)                     # 4. publisher
        self.create_subscription(Odometry, topic, self.on_odom, qos)        # 5. subscriber

    def on_odom(self, msg):                 # 6. callback: runs for EVERY new message
        ...                                 #    convert the message and send it on

def main():
    rclpy.init()                            # 7. start ROS
    rclpy.spin(OdomToTf())                  # 8. wait for messages forever
```

### Adding your own node

1. Create `src/imdl_nav/imdl_nav/my_node.py` with a class and `main()`.
2. Add it to `setup.py` under `console_scripts`:
   `'my_node = imdl_nav.my_node:main',`
3. Rebuild (`colcon build --symlink-install --packages-select imdl_nav`, or
   `nav_build` in Docker).
4. Run: `ros2 run imdl_nav my_node`

---

## Tested

The full workflow (mapping → saving the map → navigation → `go_to`,
`waypoints`, unreachable goal, canceling with Ctrl-C) was tested in the Humble
Docker image with a simulated lidar and simulated Create3 odometry. On the real
robot, check the values in `robot.yaml` and the baud rate.
