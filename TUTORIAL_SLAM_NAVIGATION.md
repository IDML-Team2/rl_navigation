# Tutorial: From Laser Scans to a Map – and Then Autonomously to a Goal

**IMDL – Intelligent Machine Design Laboratory**
Robot: iRobot **Create3** + **NVIDIA Jetson** + **RPLidar** · PC with **ROS 2 Humble** (installed directly or in Docker)
Software: teaching workspace [imdl_nav_ws](imdl_nav_ws/)

---

## Before you start: install the required software

> **Important:** even if **ROS 2 Humble is already installed**, a few packages
> are usually **missing**. Install them before the first lab session.

A standard ROS installation does not contain Nav2, the build tool
`colcon`, the message types of the Create3 or Jupyter. Install them **once**
(needs internet and the `sudo` password):

**On every PC** (Ubuntu 22.04 with ROS 2 Humble):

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

The lidar driver `sllidar_ros2` is not available via `apt`; it is built from
source on the Jetson (section 6.3). Docker users need none of the PC packages –
they are already in the container ([section 6.2, option B](#option-b-docker-container)).

What each package is for:

| Package | Needed on | Used for |
| --- | --- | --- |
| `ros-humble-navigation2` | PC | Nav2: `map_server`, `map_saver_cli`, AMCL, planner, controller, RViz tools for Nav2 |
| `ros-humble-irobot-create-msgs` | PC | message types of the Create3, e.g. for the undock command |
| `ros-humble-irobot-create-description`, `ros-humble-robot-state-publisher` | PC | the 3D model of the Create3 in RViz |
| `ros-humble-teleop-twist-keyboard` | PC, Jetson | driving the robot with the keyboard |
| `ros-humble-tf2-tools`, `ros-humble-rqt-graph` | PC | looking inside: `view_frames`, `rqt_graph` |
| `ros-humble-rviz2`, `ros-humble-rmw-fastrtps-cpp` | PC | RViz and the DDS implementation of the Create3 (usually already installed) |
| `ros-humble-slam-toolbox` | Jetson | SLAM |
| `python3-colcon-common-extensions` | PC, Jetson | `colcon build` – building the workspace |
| `python3-vcstool` | Jetson | downloading the lidar driver (`vcs import`) |
| `python3-numpy`, `python3-yaml` | PC | used by our programs and the notebooks |
| `jupyter-notebook`, `python3-matplotlib` | PC | the [notebooks](#67-using-the-notebooks) (optional, but recommended) |
| `git`, `rsync` | PC, Jetson | getting / copying code |

**Check on the PC** – every line must print a path, nothing may say "not found":

```bash
for p in nav2_amcl nav2_map_server irobot_create_msgs irobot_create_description \
         robot_state_publisher teleop_twist_keyboard tf2_tools rviz2; do
  ros2 pkg prefix $p || echo "$p MISSING"; done
colcon --help > /dev/null && echo "colcon ok"
jupyter notebook --version
```

**Check on the Jetson:**

```bash
ros2 pkg prefix slam_toolbox; ros2 pkg prefix teleop_twist_keyboard
colcon --help > /dev/null && echo "colcon ok"; vcs --version
```

---

## Contents

0. [What is this about? – Learning goals](#0-what-is-this-about--learning-goals)
1. [The system: who is who?](#1-the-system-who-is-who)
2. [ROS 2 in 10 minutes](#2-ros-2-in-10-minutes)
3. [Coordinate frames (TF) – the heart of it all](#3-coordinate-frames-tf--the-heart-of-it-all)
4. [How does SLAM work?](#4-how-does-slam-work)
5. [The workspace: packages, nodes, launch files](#5-the-workspace-packages-nodes-launch-files)
6. [One-time setup (PC, Jetson, lidar position)](#6-one-time-setup-pc-jetson-lidar-position) – incl. [using the notebooks](#67-using-the-notebooks)
7. [Practice 1: Building the map](#7-practice-1-building-the-map)
8. [What is stored where?](#8-what-is-stored-where)
9. [How do localization and navigation work?](#9-how-do-localization-and-navigation-work)
10. [Practice 2: Driving to coordinates](#10-practice-2-driving-to-coordinates)
11. [Overview: all nodes and topics](#11-overview-all-nodes-and-topics)
12. [Troubleshooting](#12-troubleshooting)
13. [Exercises](#13-exercises)
14. [Glossary](#14-glossary)
15. [Quick reference: all commands](#15-quick-reference-all-commands)

---

## 0. What is this about? – Learning goals

Imagine you are put blindfolded into an unknown room. All you have is a
measuring tape (measures distances) and you count your steps. Your task is to
**draw a map of the room** and at the same time **know where you are**. That is
exactly **SLAM**: *Simultaneous Localization And Mapping*.

Our robot does it like this:

- The **lidar** is the measuring tape: it measures the distances to the walls
  all around.
- The **wheel odometry** of the Create3 is the step counting: it tells roughly
  how far the robot has moved.

Afterwards we use the finished map to let the robot **drive to a coordinate on
its own**.

**After this tutorial you can …**

- explain which computer (Create3, Jetson, PC) does what,
- use the terms node, topic, message, TF and action,
- explain how a ROS 2 package and a node are structured,
- describe where the lidar sits on the robot and enter it correctly,
- build a map with SLAM and save it,
- explain which files are created and what they contain,
- localize the robot on the map and send it to a coordinate,
- check yourself with `ros2` commands which data flows where.

> **How to read this tutorial:** chapters 1–5 and 9 explain the theory,
> chapters 6, 7 and 10 are hands-on. Every practical step has three parts:
> **Where?** (which computer), **Command** and **What happens in the background?**

---

## 1. The system: who is who?

```
 ┌────────────────────────────── on the robot ────────────────────────────┐
 │                                                                        │
 │   ┌─────────────┐   USB    ┌──────────────────┐                        │
 │   │  RPLidar    │─────────▶│  Jetson          │                        │
 │   │  (spins,    │          │  (small Linux    │                        │
 │   │   measures  │          │   computer)      │                        │
 │   │   distances)│          └────────┬─────────┘                        │
 │   └─────────────┘                   │ network                          │
 │                            ┌────────┴─────────┐                        │
 │                            │  iRobot Create3  │  wheels, encoders,     │
 │                            │  (mobile base)   │  IMU, bumper           │
 │                            └──────────────────┘                        │
 └────────────────────────────────────┬───────────────────────────────────┘
                                      │  Wi-Fi: ROS 2 messages (+ SSH)
                                      ▼
                         ┌──────────────────────────┐
                         │  PC / laptop             │
                         │  ROS 2 Humble:           │
                         │  RViz, saving maps, Nav2 │
                         └──────────────────────────┘
```

| Device | Job | How do you use it? |
| --- | --- | --- |
| **RPLidar** | Spins about 10 times per second and measures several hundred distances all around in every turn. | Not directly – it is plugged into the Jetson via USB (`/dev/ttyUSB0`). |
| **Create3** | Drives, counts wheel turns (→ odometry), reports bumper hits. Has its own built-in ROS 2 computer. | Not directly – it only sends and receives ROS messages under the namespace `/Team1`. |
| **Jetson** | Reads the lidar, puts the odometry into the TF system, runs SLAM during mapping. | With a screen, mouse and keyboard plugged in, **or** remotely via **SSH** from the PC. |
| **PC** | Shows everything (RViz), saves maps, runs localization and navigation (Nav2). | Directly. ROS 2 Humble is installed on it (or runs in a Docker container). |

**Rule of thumb:** everything about the **robot's body** (sensors, odometry,
where the lidar sits) runs on the **Jetson**. The **"thinking"** (loading the
map, localizing, planning a path) runs on the **PC**. The only exception: SLAM
runs on the Jetson during mapping, right next to the sensor data.

### Which ROS version?

Create3 and Jetson run ROS 2 **Humble**. Different ROS versions do not talk to
each other reliably, so the PC must run Humble as well:

- **PC with ROS 2 Humble installed** (Ubuntu 22.04): use it directly. This is
  the normal case for the course PCs.
- **PC with another version or OS:** use the prepared Docker container – a
  small, isolated Linux with Humble and all packages (see
  [docker/Dockerfile](docker/Dockerfile)).

Apart from the setup in chapter 6, all commands are the same for both.

### Kinds of terminals – always look at the prompt!

| Prompt looks like | You are on … | Used for |
| --- | --- | --- |
| `student@pc:~$` | the PC (with Docker: **outside** the container) | RViz, saving maps, Nav2, sending goals, teleop (with Docker: only `./run.sh`, `ssh`, editing files) |
| `root@pc:/ws#` | the PC **inside** the Docker container (Docker users only) | RViz, saving maps, Nav2, sending goals, teleop |
| `nano@nano-team1-desktop:~$` (your Jetson's user and name) | the Jetson (on its own screen or via SSH) | lidar, SLAM |

> **Most common beginner mistake:** typing a command into the wrong terminal.
> Before you press Enter: look at the prompt!

---

## 2. ROS 2 in 10 minutes

ROS 2 (Robot Operating System) is not an operating system but a toolkit that
lets many small programs work together.

| Term | Meaning | Example here |
| --- | --- | --- |
| **Node** | A running program with exactly one job. | `sllidar_node` reads the lidar. |
| **Topic** | A named "channel" that messages flow through. | `/scan`, `/Team1/odom`, `/map` |
| **Message** | A data packet of a fixed type (like a form with fixed fields). | `sensor_msgs/msg/LaserScan` |
| **Publisher / subscriber** | A node *publishes* on a topic, any number of others *subscribe* to it. | `slam_toolbox` **and** RViz subscribe to `/scan`. |
| **Package** | Folder with related nodes, launch files and settings. | `imdl_nav`, `slam_toolbox`, `nav2_amcl` |
| **Workspace** | Folder in which you build your own packages. | `imdl_nav_ws` |
| **Launch file** | Starts several nodes at once with their parameters. | `mapping.launch.py` |
| **Parameter** | Settings of a node, often from a YAML file. | `resolution: 0.03` in [slam_toolbox.yaml](imdl_nav_ws/src/imdl_nav/config/slam_toolbox.yaml) |
| **Action** | A longer job with progress feedback and a final result. | `/navigate_to_pose` – "drive there" |
| **TF** | The system that keeps track of all coordinate frames. | `map → odom → base_link → laser` |

**Analogy:** topics are like radio stations. The lidar node "broadcasts" on
`/scan`. Anyone who wants to listen simply tunes in. The broadcaster does not
know (and does not need to know) who is listening.

### How do the computers find each other?

There is **no central server**. Nodes find each other automatically
("discovery" via DDS). For that, three things must be true:

1. All devices are in the **same network**.
2. All use the same **`ROS_DOMAIN_ID`** – here `1`.
   This number separates the teams. Different ID → they can't see each other.
   Same ID as another team → you might control their robot!
3. All use the same DDS implementation: `RMW_IMPLEMENTATION=rmw_fastrtps_cpp`.

You set this once in `~/.bashrc` (chapter 6). In the Docker container it is
set automatically by [docker/bashrc_ros.sh](docker/bashrc_ros.sh).

### Namespace `/Team1`

All topics of the Create3 start with `/Team1/…`, e.g. `/Team1/odom` and
`/Team1/cmd_vel`. This way several robots can share one network.

> **This tutorial uses `/Team1` and `ROS_DOMAIN_ID=1` as examples.** If your
> team has other values (e.g. `/Team2` and `2`), replace them in every command
> you type. [Section 6.1](#61-your-teams-values) lists everything you have to
> change.

### The most important tools for looking inside

```bash
ros2 node list                         # Which nodes are running?
ros2 topic list                        # Which topics exist?
ros2 topic info /scan --verbose        # Who publishes/subscribes /scan? Which type?
ros2 topic hz /scan                    # How often do messages arrive?
ros2 topic echo /Team1/odom --once     # Show one message
ros2 interface show sensor_msgs/msg/LaserScan   # What does a message type look like?
ros2 run rqt_graph rqt_graph           # Graphical overview of all nodes and topics
```

> **Tip:** these commands are your "X-ray glasses". Use them at every step of
> this tutorial – that is the only way to really understand what happens.

### The three most important message types

**`sensor_msgs/msg/LaserScan`** – one full lidar revolution:

```text
header:
  stamp:       time of the measurement
  frame_id:    coordinate frame the measurement was taken in (here: laser)
angle_min, angle_max, angle_increment:   which angle belongs to which reading
range_min, range_max:                    valid measuring range in meters
ranges:      [1.23, 1.25, 1.27, inf, ...]   ← distance in meters per angle
intensities: [...]                          ← reflection strength
```

**`nav_msgs/msg/Odometry`** – "this is how far I drove according to my wheels":

```text
header.frame_id: odom          child_frame_id: base_link
pose.pose.position:    x, y, z          (meters)
pose.pose.orientation: x, y, z, w       (quaternion, see chapter 10)
twist.twist.linear.x, twist.twist.angular.z   (current velocity)
```

**`geometry_msgs/msg/Twist`** – a velocity command:

```text
linear.x:  forward speed in m/s
angular.z: turning speed in rad/s (positive = to the left)
```

---

## 3. Coordinate frames (TF) – the heart of it all

A point "1 m in front of me" means something different to the robot than
"1 m from the origin of the room". ROS therefore manages several coordinate
systems (**frames**) and the transforms between them. The whole system is
called **TF**; its data flows on the topics `/tf` (changing) and `/tf_static`
(fixed).

```
   map  ──────▶  odom  ──────▶  base_link  ──────▶  laser
    │              │                │                 │
  fixed in     where the        center of         center of
  the room     wheels think     the robot         the lidar
               it started       x = forward       (where it is mounted)
               (drifts)
```

| Transform | Meaning | Who publishes it? | Where? |
| --- | --- | --- | --- |
| `map → odom` | correction of the odometry drift | **slam_toolbox** (mapping) or **AMCL** (navigation) | Jetson or PC |
| `odom → base_link` | position according to the wheels | **odom_to_tf** (our node) | Jetson |
| `base_link → laser` | where the lidar is mounted on the robot (fixed) | **lidar_tf** (`static_transform_publisher`) | Jetson |

- `map`: fixed in the room. `(0, 0)` = the place where SLAM was started.
- `odom`: where the wheels "believe" the robot started.
- `base_link`: fixed to the robot, at the center of the base. **x points
  forward, y to the left, z up.**
- `laser`: fixed to the lidar. Every scan carries `frame_id: laser`.

### Why is there `map` AND `odom`? – The most important idea of this tutorial

Odometry counts wheel turns. In the short term this is very accurate, but every
little bit of slip adds up: after a few minutes it is, say, 20 cm and 5° off.
We say: **odometry drifts**.

SLAM (and later AMCL) compares the laser scans with the map and therefore knows
where the robot *really* is. Instead of changing the odometry, it publishes a
**correction**: the transform `map → odom`.

```
   true pose = (map → odom)  ∘  (odom → base_link)
                correction        odometry
                from SLAM/AMCL    from the wheels
                slow, accurate    fast, drifts
```

This gives you the best of both worlds: the fast, smooth odometry and the
long-term accuracy of laser localization.

> **Rule:** every transform must have **exactly one** publisher. If SLAM and
> AMCL run at the same time, both publish `map → odom` and "fight" over the
> position – the robot jumps. So **never** run both at once.

### Why does the lidar need its own transform?

The lidar measures "1.2 m at 30°" – from **its own** point of view. To turn this
into a point in the room, SLAM must know where the lidar sits on the robot and
how it is rotated. That is what `base_link → laser` describes. How to measure
and enter it is explained in [section 6.4](#64-where-is-the-lidar-on-the-robot).

### Why are there `odom_to_tf` and `scan_restamper`?

The Create3 publishes its odometry as the topic `/Team1/odom`. SLAM, AMCL and
Nav2, however, look up the position through **TF**. Our node
[odom_to_tf.py](imdl_nav_ws/src/imdl_nav/imdl_nav/odom_to_tf.py) therefore turns
every odometry message into a TF transform `odom → base_link`.

There is a timing problem: for every scan, SLAM asks "Where was the robot
**exactly at the time of this scan**?". For this, the time stamps of scan and
TF must come from **the same clock**. But the lidar and the Create3 have their
own clocks. Therefore both nodes stamp their data with the **Jetson's clock**:

- `odom_to_tf`: time stamp = Jetson time when the message arrives.
- [scan_restamper.py](imdl_nav_ws/src/imdl_nav/imdl_nav/scan_restamper.py):
  reads `/scan_raw`, sets the time stamp to **Jetson time minus 100 ms** and
  publishes the result on `/scan`. The 100 ms make sure the matching TF is
  already in the buffer.

> **Remember:** during navigation, AMCL and Nav2 run on the PC and process data
> with Jetson time stamps. So the Jetson and PC clocks should agree as well
> (difference < 0.1 s).

**`odom_to_tf` also sets the odometry to zero at start.** The Create3 counts its
odometry from the moment it was **switched on** – if it has driven or was
carried since then, `/Team1/odom` might say e.g. x = 1.8 m, y = −1.2 m. SLAM
would then put the origin of the new map where the Create3 was switched on, not
where the robot stands – in RViz the robot and the map appear off-center.
Therefore `odom_to_tf` remembers the first odometry pose it receives and
publishes everything relative to it: `odom → base_link` starts at (0, 0, 0)
every time `robot.launch.py` or `mapping.launch.py` starts. Its log line shows
the raw value it counted as zero:
`Odometry received ... (Create3 odometry at start: x=1.80 m, y=-1.20 m, ...; counted as 0)`.

Consequence: do **not** restart `robot.launch.py` on the Jetson while
`navigation.launch.py` is running – the odometry would jump back to zero and
AMCL would lose the robot. If it happened, set **2D Pose Estimate** in RViz.

### Looking at TF yourself

```bash
ros2 run tf2_tools view_frames             # creates frames_<date>.pdf with the whole TF tree
ros2 run tf2_ros tf2_echo map base_link    # current robot pose on the map
ros2 run tf2_ros tf2_echo base_link laser  # where is the lidar mounted?
```

---

## 4. How does SLAM work?

We use **slam_toolbox** (node `async_slam_toolbox_node`). Simplified, it does
the following in a loop:

```
 ┌──────────────────────────────────────────────────────────────────────┐
 │ 1. Odometry says: "I drove about 10 cm forward."                     │
 │ 2. A new scan arrives.                                               │
 │ 3. SCAN MATCHING: shift/rotate the scan until it fits the map so far │
 │    as well as possible → more accurate pose.                         │
 │ 4. Store pose + scan as a new NODE in the POSE GRAPH.                │
 │ 5. LOOP CLOSURE: am I at a place I have seen before?                 │
 │    → yes: optimize the whole graph, iron out old errors.             │
 │ 6. Every 5 s: draw the grid map from all nodes + scans and publish   │
 │    it on /map.                                                       │
 │ 7. Publish the correction map → odom on /tf.                         │
 └──────────────────────────────────────────────────────────────────────┘
```

### The grid map (occupancy grid)

The map is an image made of small squares ("cells"). Here every cell is
**3 cm × 3 cm** (`resolution: 0.03`). Every cell has one of three states:

| State | Value in `/map` | Color in the image | Meaning |
| --- | --- | --- | --- |
| free | 0 | white | The laser beam passed through here. |
| occupied | 100 | black | The laser beam hit something here. |
| unknown | −1 | gray | The lidar never looked here. |

### The parameters in [slam_toolbox.yaml](imdl_nav_ws/src/imdl_nav/config/slam_toolbox.yaml)

| Parameter | Value | Meaning |
| --- | --- | --- |
| `mode` | `mapping` | Build a new map (not just localize). |
| `scan_topic` | `/scan` | The time-corrected scan. |
| `odom_frame` / `map_frame` / `base_frame` | `odom` / `map` / `base_link` | The frames from chapter 3. |
| `resolution` | `0.03` | Cell size 3 cm. Smaller cells show walls more precisely, but below ~2 cm the lidar's accuracy is not good enough and the map gets frayed. |
| `max_laser_range` | `12.0` | Readings farther than 12 m are ignored. |
| `minimum_travel_distance` / `_heading` | `0.10` / `0.10` | New node only after 10 cm or 0.1 rad (≈ 6°) of motion. |
| `map_update_interval` | `2.0` | `/map` is republished every 2 s. |
| `do_loop_closing` | `true` | Loop closure enabled. |
| `loop_search_maximum_distance` | `4.0` | Look for known places within 4 m. |

> **That's why you drive slowly:** when turning fast, the scan gets smeared
> (the lidar needs ~0.1 s per revolution), scan matching fails and the map gets
> "double walls". **That's why you return to the start:** then loop closure can
> correct the accumulated error.

---

## 5. The workspace: packages, nodes, launch files

Everything we wrote ourselves is in the teaching workspace
[imdl_nav_ws](imdl_nav_ws/). It contains a single package: `imdl_nav`.
Third-party packages (lidar driver, slam_toolbox, Nav2, RViz) are only
**used**, not changed.

### 5.1 What goes where?

```
imdl_nav_ws/
├── jetson.repos              ← where the lidar driver comes from (Jetson only)
├── notebooks/                ← Jupyter notebooks to explore scans, maps, poses (PC)
└── src/imdl_nav/             ← our package
    ├── package.xml           ← name + dependencies
    ├── setup.py              ← what gets installed + command names
    ├── imdl_nav/             ← Python code of the nodes
    ├── launch/               ← launch files
    ├── behavior_trees/       ← how Nav2 combines planning, driving and recovery
    ├── config/               ← parameters (YAML), incl. robot.yaml = namespace + robot geometry
    └── rviz/                 ← RViz view
```

| File | Runs on | Job |
| --- | --- | --- |
| [odom_to_tf.py](imdl_nav_ws/src/imdl_nav/imdl_nav/odom_to_tf.py) | Jetson | node: `/Team1/odom` → TF `odom → base_link` |
| [scan_restamper.py](imdl_nav_ws/src/imdl_nav/imdl_nav/scan_restamper.py) | Jetson | node: `/scan_raw` → `/scan` with Jetson time stamp |
| [robot.launch.py](imdl_nav_ws/src/imdl_nav/launch/robot.launch.py) | Jetson | starts the lidar driver, the two nodes above and the lidar TF (from `robot.yaml`) |
| [mapping.launch.py](imdl_nav_ws/src/imdl_nav/launch/mapping.launch.py) | Jetson | `robot.launch.py` + slam_toolbox |
| [rviz.launch.py](imdl_nav_ws/src/imdl_nav/launch/rviz.launch.py) | PC | RViz with a ready-made view |
| [navigation.launch.py](imdl_nav_ws/src/imdl_nav/launch/navigation.launch.py) | PC | load map + AMCL + Nav2 (robot size from `robot.yaml`) |
| [go_to.py](imdl_nav_ws/src/imdl_nav/imdl_nav/go_to.py) | PC | program: drive to one coordinate |
| [waypoints.py](imdl_nav_ws/src/imdl_nav/imdl_nav/waypoints.py) | PC | program: drive to points from [waypoints.yaml](imdl_nav_ws/src/imdl_nav/config/waypoints.yaml) |
| [nav_client.py](imdl_nav_ws/src/imdl_nav/imdl_nav/nav_client.py) | PC | shared action client for `go_to` and `waypoints` |
| [robot.yaml](imdl_nav_ws/src/imdl_nav/config/robot.yaml) | Jetson + PC | your robot: namespace (e.g. `/Team1`) and geometry in cm – lidar position, robot size, safety margin |
| [nav2.yaml](imdl_nav_ws/src/imdl_nav/config/nav2.yaml) | PC | all other parameters for AMCL and Nav2, commented in detail |
| [navigate.xml](imdl_nav_ws/src/imdl_nav/behavior_trees/navigate.xml) | PC | behavior tree: plan → follow → recover |

The workspace is **identical** on both computers. Each computer only starts
the launch files meant for it.

### 5.2 Which third-party packages does each computer need?

| Package | Contains | Jetson | PC |
| --- | --- | :---: | :---: |
| `sllidar_ros2` | lidar driver `sllidar_node` | ✔ (from source, see [jetson.repos](imdl_nav_ws/jetson.repos)) | – |
| `slam_toolbox` | SLAM | ✔ | (✔) |
| `tf2_ros` | `static_transform_publisher`, `tf2_echo` | ✔ | ✔ |
| `teleop_twist_keyboard` | keyboard driving | ✔ | ✔ |
| `nav2_*` (map_server, amcl, planner, controller, …) | localization and navigation | – | ✔ |
| `rviz2` | visualization | – | ✔ |

How to install them is described in chapter 6.

### 5.3 How is a package structured?

For `ros2 run imdl_nav odom_to_tf` to work, four files must fit together:

```
package.xml        <name>imdl_nav</name>                   ← the package name
setup.py           'odom_to_tf = imdl_nav.odom_to_tf:main'  ← command name = file:function
setup.cfg          install_scripts=$base/lib/imdl_nav      ← where "ros2 run" finds the command
resource/imdl_nav  (empty file)                            ← marker: "this is a ROS package"
```

`colcon build` reads these files and puts everything into `install/imdl_nav/`.
`source install/setup.bash` tells the current shell that this folder exists.
Only then do `ros2 run` and `ros2 launch` find the package.

### 5.4 What does a node look like inside?

All our nodes have the same shape. Here is `odom_to_tf.py`, slightly shortened:

```python
class OdomToTf(Node):                                   # 1. class inherits from Node
    def __init__(self):
        super().__init__('odom_to_tf')                  # 2. name in "ros2 node list"
        odom_topic = self.declare_parameter(            # 3. parameter with default value
            'odom_topic', '/Team1/odom').value
        self.tf_broadcaster = TransformBroadcaster(self)            # 4. "publisher" for /tf
        self.create_subscription(                                    # 5. subscriber
            Odometry, odom_topic, self.on_odom, qos_profile_sensor_data)

    def on_odom(self, msg):                             # 6. callback: runs for EVERY message
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()    # Jetson clock!
        t.header.frame_id = 'odom'
        t.child_frame_id = 'base_link'
        t.transform.translation.x = msg.pose.pose.position.x
        t.transform.translation.y = msg.pose.pose.position.y
        t.transform.rotation = msg.pose.pose.orientation
        self.tf_broadcaster.sendTransform(t)            # 7. send it on

def main():
    rclpy.init()                                        # 8. start ROS
    rclpy.spin(OdomToTf())                              # 9. wait for messages forever
```

The pattern **"subscribe → convert in the callback → publish"** appears in
very many ROS nodes. `scan_restamper.py` is built the same way.

> **QoS – why `qos_profile_sensor_data`?** The Create3 publishes its odometry
> as "best effort" (rather fast than complete). A subscriber that demands
> "reliable" then receives **nothing at all**. A common reason for "the topic
> exists, but nothing arrives".

### 5.5 What does a launch file look like?

A launch file is a Python program that returns a list of nodes. Excerpt from
`robot.launch.py`:

```python
Node(
    package='sllidar_ros2',             # from which package
    executable='sllidar_node',          # which program
    name='sllidar_node',                # name in "ros2 node list"
    parameters=[{                       # parameters
        'serial_port': '/dev/ttyUSB0',
        'frame_id': 'laser',
    }],
    remappings=[('scan', '/scan_raw')], # rename a topic
),
```

**Remapping** means: the driver thinks it publishes on `scan`, the launch file
redirects that to `/scan_raw`. This is how you chain nodes
(`sllidar_node → scan_restamper`) without changing their code.

**Launch arguments** (`DeclareLaunchArgument`) are settings you can change at
start-up, e.g. `ros2 launch imdl_nav robot.launch.py serial_baudrate:=115200`.
`ros2 launch imdl_nav robot.launch.py --show-args` lists all arguments.

---

## 6. One-time setup (PC, Jetson, lidar position)

### 6.1 Your team's values

| Value | Example in this tutorial | Your value |
| --- | --- | --- |
| Robot namespace | `/Team1` | |
| `ROS_DOMAIN_ID` | `1` | |
| Jetson IP address (`JETSON_IP`) | e.g. `10.23.64.181` | |
| User on the Jetson (`JETSON_USER`) | e.g. `nano` | |
| Lidar model / baud rate | C1 / `460800` | |
| Lidar position `x_cm`, `y_cm`, `z_cm` (in `robot.yaml`) | `0`, `0`, `13.5` | |
| Lidar rotation `yaw_deg` (in `robot.yaml`) | `0` | |
| Something sticking out of the round body? (`footprint_cm`) | no | |

#### `JETSON_USER@JETSON_IP` – how to connect to your Jetson

Commands that connect from the PC to the Jetson (`ssh`, `rsync`) contain
`JETSON_USER@JETSON_IP`. Replace it with your own values, e.g.
`nano@10.23.64.181` – **without** any brackets.

How to find them – on the Jetson (with screen and keyboard):

```bash
whoami              # JETSON_USER, e.g. nano
hostname -I         # JETSON_IP – the first address, e.g. 10.23.64.181
hostname            # the Jetson's name, e.g. nano-team1-desktop
```

Instead of the IP you can also use the name with `.local`, e.g.
`nano@nano-team1-desktop.local`. This keeps working when the router gives the
Jetson a new IP. Test the connection from the PC:

```bash
ping -c 3 JETSON_IP            # must show replies
ssh JETSON_USER@JETSON_IP      # must ask for the password
```

PC and Jetson must be in the **same network**: the first three numbers of
their IP addresses are usually the same (PC: `ip -4 -br addr`).

#### Different team? What to change

Every team has its own **domain ID** and its own **namespace**. Both must be
the same on the Create3, the Jetson and the PC:

- **Domain ID** decides *which computers see each other*. Wrong ID → you see
  nothing. Same ID as another team → you see (and may drive!) their robot.
- **Namespace** decides *which topic names the Create3 uses*. Wrong namespace →
  the topics exist, but our nodes listen to the wrong names: the odometry
  never arrives and the robot does not move.

Example below: team 2 with `ROS_DOMAIN_ID=2` and namespace `/Team2`.

| Value | Where | How |
| --- | --- | --- |
| Domain ID | **Create3** | web interface (robot IP in a browser) → *Application → Configuration* → *ROS 2 Domain ID*. Usually done by the supervisor. |
| | **Jetson** | `~/.bashrc`: `export ROS_DOMAIN_ID=2` (see the commands below) |
| | **PC** (Humble installed directly) | `~/.bashrc`: `export ROS_DOMAIN_ID=2` |
| | **PC** (Docker) | `export ROS_DOMAIN_ID=2` in the **PC's** `~/.bashrc` (outside the container), then close all container terminals and start `./run.sh` again. Or once: `ROS_DOMAIN_ID=2 ./run.sh` |
| Namespace | **Create3** | web interface → *Application → Configuration* → *ROS 2 Namespace*. Usually done by the supervisor. |
| | **`robot.yaml`** (on Jetson **and** PC) | `namespace: /Team2` in [config/robot.yaml](imdl_nav_ws/src/imdl_nav/config/robot.yaml). All our launch files read it from there. |
| | **commands you type** | replace `/Team1` with `/Team2`, e.g. in teleop (`-r cmd_vel:=/Team2/cmd_vel`), undock (`/Team2/undock`), the emergency stop (`/Team2/cmd_vel`) and checks like `ros2 topic hz /Team2/odom` |

**Changing the domain ID** in `~/.bashrc` (if the line already exists, this
replaces it; otherwise it adds it). Run it on the Jetson and on the PC:

```bash
grep -q '^export ROS_DOMAIN_ID=' ~/.bashrc \
  && sed -i 's/^export ROS_DOMAIN_ID=.*/export ROS_DOMAIN_ID=2/' ~/.bashrc \
  || echo 'export ROS_DOMAIN_ID=2' >> ~/.bashrc
```

Then **open a new terminal** (old terminals keep the old value) and run
`ros2 daemon stop` once, so the ROS command-line tools forget the old network.

**Not sure which namespace your Create3 uses?** With the right domain ID, list
its topics – the part before `/odom` is the namespace:

```bash
ros2 topic list | grep odom          # e.g. /Team2/odom  →  namespace /Team2
```

**Check:** the launch files print the namespace they use,
e.g. `Robot namespace: /Team2 (odometry from /Team2/odom)`, and `odom_to_tf`
must print `Odometry received`. If it keeps saying `Waiting for odometry on
/Team1/odom ...`, the namespace in `robot.yaml` is wrong.

To try another namespace once without editing the file, every launch file
accepts it as an argument: `ros2 launch imdl_nav robot.launch.py namespace:=/Team2`.

### 6.2 PC

Choose **one** of the two options. After the setup, everything else is the same.

#### Option A: ROS 2 Humble installed directly (no Docker)

This is the normal case for the course PCs (Ubuntu 22.04 with ROS 2 Humble).

**1. Install packages** – if not done yet, see
["Before you start"](#before-you-start-install-the-required-software):

```bash
sudo apt update
sudo apt install ros-humble-navigation2 ros-humble-irobot-create-msgs \
                 ros-humble-irobot-create-description ros-humble-robot-state-publisher \
                 ros-humble-teleop-twist-keyboard ros-humble-tf2-tools \
                 ros-humble-rqt-graph ros-humble-rviz2 ros-humble-rmw-fastrtps-cpp \
                 python3-colcon-common-extensions python3-numpy python3-yaml \
                 jupyter-notebook python3-matplotlib git rsync
```

**2. Network settings** (must match the Jetson and the Create3):

```bash
echo 'source /opt/ros/humble/setup.bash' >> ~/.bashrc
echo 'export ROS_DOMAIN_ID=1' >> ~/.bashrc         # your team's domain ID (6.1)
echo 'export RMW_IMPLEMENTATION=rmw_fastrtps_cpp' >> ~/.bashrc
source ~/.bashrc
```

**3. Copy and build the workspace.** Copy the folder `imdl_nav_ws` (from the
course repository or a USB stick) to your home folder, then:

```bash
cd ~/imdl_nav_ws
colcon build --symlink-install --packages-select imdl_nav
echo 'source ~/imdl_nav_ws/install/setup.bash' >> ~/.bashrc
source ~/.bashrc
mkdir -p ~/maps                          # your maps will be stored here
```

What happens:

- `colcon build` builds the package and puts it into `~/imdl_nav_ws/install/`.
- `--packages-select imdl_nav` builds only our package (the lidar driver is
  only needed on the Jetson).
- The line in `~/.bashrc` makes every new terminal know the package.

#### Option B: Docker container

For PCs without ROS 2 Humble. Allow Docker without `sudo` (then log out and
in once):

```bash
sudo usermod -aG docker $USER
```

Build the image, start the container and build the workspace:

```bash
cd ~/imdl_slam_nav/docker
./run.sh --build        # builds the image "imdl-nav-humble" and starts the container
nav_build               # inside the container: builds imdl_nav_ws
```

What happens:

- [docker/run.sh](docker/run.sh) starts the container `imdl_nav` and **mounts
  folders of the PC** into it:
  - `imdl_nav_ws/` → `/nav_ws` in the container (our workspace)
  - `~/maps` on the PC → `/root/maps` in the container (the maps; since
    `~` is `/root` in the container, `~/maps` works in both)
- `nav_build` (defined in [docker/bashrc_ros.sh](docker/bashrc_ros.sh)) runs
  `colcon build --symlink-install` in `/nav_ws`. Every new container shell
  sources the workspace automatically.
- Every further terminal: `cd ~/imdl_slam_nav/docker && ./run.sh` opens another
  shell in the same container.
- All packages from "Before you start", including Jupyter, are already in the
  image ([Dockerfile](docker/Dockerfile)). If your image is older, rebuild it
  once with `./run.sh --build`.

#### For both options

`--symlink-install` means: Python files, launch files and YAML files are only
*linked*. If you change them, you do **not** need to rebuild. You only need to
rebuild when **new** files are added.

### 6.3 Jetson

ROS 2 Humble is already installed on the Jetson.

#### How do you work on the Jetson?

| Way | How | Good for |
| --- | --- | --- |
| **Screen, mouse and keyboard** | plug them into the Jetson and open a terminal on its desktop | setup, building, first tests while the robot stands still |
| **SSH from the PC** | `ssh JETSON_USER@JETSON_IP` in a PC terminal | everything while the robot is driving (no cables) |

Both are equivalent: whenever this tutorial says "on the Jetson", type the
command into a terminal on the Jetson's desktop **or** into an SSH terminal.

- Programs you start in a terminal on the Jetson's desktop **keep running**
  when you unplug the screen and keyboard afterwards. So you can start
  `mapping.launch.py` with the screen attached, unplug everything and then
  drive the robot from the PC.
- With SSH, typing the password shows nothing – that is normal. Programs started
  over SSH stop when you close that terminal or the Wi-Fi drops.

#### Step by step

**1. Install packages** (on the Jetson, needs internet) – if not done yet, see
["Before you start"](#before-you-start-install-the-required-software):

```bash
sudo apt update
sudo apt install ros-humble-slam-toolbox ros-humble-teleop-twist-keyboard \
                 python3-colcon-common-extensions python3-vcstool git rsync
```

**2. Network settings** (must match the Create3):

```bash
echo 'export ROS_DOMAIN_ID=1' >> ~/.bashrc         # your team's domain ID (6.1)
echo 'export RMW_IMPLEMENTATION=rmw_fastrtps_cpp' >> ~/.bashrc
```

**3. Allow access to the lidar** (then log out and in again):

```bash
sudo usermod -aG dialout $USER
```

Linux only allows the group `dialout` to access serial devices like
`/dev/ttyUSB0`. Without this step the lidar driver reports
`Error, cannot bind to the specified serial port`.

**4. Copy the workspace to the Jetson.** Two ways:

*Way 1 – USB stick:*

1. On the PC: if the Jetson has **no internet**, first download the lidar
   driver into the workspace:
   ```bash
   git clone https://github.com/Slamtec/sllidar_ros2.git ~/imdl_nav_ws/src/sllidar_ros2
   ```
2. Copy the folder `imdl_nav_ws` to the USB stick, **without** the folders
   `build`, `install` and `log`. They belong to the PC and do not work on the
   Jetson.
3. On the Jetson: plug in the stick and copy the folder into the home folder
   (file manager, or in a terminal):
   ```bash
   cp -r /media/$USER/<STICK_NAME>/imdl_nav_ws ~/
   rm -rf ~/imdl_nav_ws/build ~/imdl_nav_ws/install ~/imdl_nav_ws/log   # in case they were copied
   ```

*Way 2 – over the network* (on the PC; Docker users: outside the container):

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
vcs import src < jetson.repos           # downloads sllidar_ros2 (skip if it came via USB)
colcon build --symlink-install          # 1–3 minutes the first time
echo 'source ~/imdl_nav_ws/install/setup.bash' >> ~/.bashrc
source ~/.bashrc
```

`vcs import` reads [jetson.repos](imdl_nav_ws/jetson.repos) and downloads the
lidar driver in exactly the version tested in the course. It is written in C++
and is therefore compiled on the Jetson itself.

> **Many `warning:` lines while building are normal.** They come from the
> source code of the lidar driver (e.g. `unused parameter`, `zero-size array`),
> as does `1 package had stderr output: sllidar_ros2`. What counts is the last
> line: `Summary: 2 packages finished`. A real problem looks like `error:` and
> `Failed <<< sllidar_ros2` / `1 package failed`.

**6. Check:**

```bash
ros2 pkg executables imdl_nav           # odom_to_tf, scan_restamper, go_to, waypoints
ros2 pkg prefix sllidar_ros2            # must print a path
ros2 pkg prefix slam_toolbox            # must print a path
ls -l /dev/ttyUSB0                      # lidar plugged in?
timedatectl | grep synchronized         # clock synchronized? → yes
```

**The Create3** is configured through its web interface (robot IP address in a
browser, *Application → Configuration*): namespace `/Team1`, domain ID `1`,
RMW `rmw_fastrtps_cpp`. This is normally done already.

### 6.4 Where is the lidar on the robot?

SLAM and AMCL need to know **exactly** where the lidar sits on the robot. This
is the transform `base_link → laser`. You describe it in **one file**:
[config/robot.yaml](imdl_nav_ws/src/imdl_nav/config/robot.yaml), in
**centimeters and degrees**. `robot.launch.py` reads it, converts it to meters
and radians and publishes the transform (node `lidar_tf`).

#### Why does it matter?

The lidar measures every point relative to **itself**. TF converts it into the
robot frame using the mounting position:

```
   point in base_link  =  lidar position  +  (rotation by yaw) · point measured by the lidar
```

If the lidar is **not** in the middle but, say, 10 cm in front, a wall that the
lidar sees 1.00 m ahead is in fact 1.10 m in front of the robot center. If you
enter the wrong position:

| Wrong value | What you see |
| --- | --- |
| `yaw_deg` off by 180° | obstacles in front of the robot appear behind it |
| `yaw_deg` off by a few degrees | when driving straight, walls slide sideways; the map is "twisted" |
| `x_cm` / `y_cm` wrong | when **turning on the spot**, walls move in circles; the map gets blurred or double walls; Nav2 misjudges distances to obstacles |
| `z_cm` wrong | almost no effect for 2D mapping |

Turning on the spot is the critical case: the robot rotates about its center.
The lidar, if it is off-center, moves on a circle around it. Only with the
correct `x_cm` / `y_cm` does TF compensate for that circle.

#### The reference point: `base_link`

`base_link` is the **center of the Create3**: the middle point between the two
drive wheels, which is also the center of the round body and the point the
robot turns around. Directions:

```
                       front (bumper)
                            +x
                            ▲
                            │
                 +y ◀───────●───────  −y
                 left       │ base_link     right
                            │
                           −x
                           back
```

#### Measuring

1. Find the **center of the lidar**: the axis around which its head spins.
2. Measure from the robot center to the lidar center, in **centimeters**:
   - `x_cm`: how far **in front** (positive) or **behind** (negative).
   - `y_cm`: how far to the **left** (positive) or **right** (negative).
   - `z_cm`: height of the lidar's measuring plane (rarely critical; default `13.5`).
3. `yaw_deg`: the direction the lidar's 0-degree mark points to – `0` = forward,
   `180` = backward, `90` = left, `-90` = right. Do not guess it, find it with
   **Check 1** below.
4. `ignore_closer_than_cm`: Nav2 ignores lidar readings closer than this
   (default 12 cm). They usually hit the robot itself, e.g. the lidar mount.
   If the lidar is far off-center and sees parts of the robot farther away,
   increase this value.

#### Entering the values

Open [config/robot.yaml](imdl_nav_ws/src/imdl_nav/config/robot.yaml) and edit
the section `lidar`. Example: lidar 8 cm in front of the center, 2 cm to the
right, mounted turned around:

```yaml
lidar:
  x_cm: 8.0
  y_cm: -2.0
  z_cm: 13.5
  yaw_deg: 180.0
  ignore_closer_than_cm: 12
```

- The file is used on **both** computers (lidar position on the Jetson, robot
  size on the PC, see 6.5). Keep it **identical** on both: change it on one and
  copy it to the other (USB or `rsync`, see 6.3).
- No rebuild is needed (`--symlink-install`), just restart the launch file.
- `robot.launch.py` prints the values it uses:
  `Lidar mounted at x=0.080 m, y=-0.020 m, z=0.135 m, yaw=180.0 deg (from robot.yaml)`.

Check the result. The transform only exists while `robot.launch.py` (or
`mapping.launch.py`) is running, so start it in one terminal on the Jetson and
run the check in a **second** terminal:

```bash
ros2 launch imdl_nav robot.launch.py           # terminal 1 (Jetson), keep it running
```

```bash
ros2 run tf2_ros tf2_echo base_link laser
# Translation: [0.080, -0.020, 0.135]
# Rotation: in RPY (degree) [0.000, -0.000, 180.000]
```

> **Important:** the map is only as good as these values. Measure them
> **before** building the map, and use the **same** values for mapping and
> navigation.

#### Checking the values (with `mapping.launch.py` and RViz running, see chapter 7)

**Check 1 – direction (`yaw_deg`):** set RViz's *Fixed Frame* (top left,
"Global Options") to `base_link`. Put an obstacle (box, leg) directly **in
front of** the bumper. The red scan points must appear **in front of** the
robot, in the direction of the **red x-axis** of `base_link`. If they appear
behind it: set `yaw_deg: 180` and restart. If they appear on the left or
right: `±90`.

The **robot model** in RViz helps here: the lidar is drawn at the position from
`robot.yaml`, and its **red nose** points where `yaw_deg` says the lidar's
0-degree direction is. If the black puck is not where the real lidar sits on
your robot, `x_cm` / `y_cm` are wrong.

**Check 2 – distance (`x_cm`):** place the robot so that its bumper is
exactly 1.00 m from a straight wall (measuring tape). The robot center is then
1.00 m + robot radius (17 cm) from the wall. Use the RViz tool **Measure**
from the `base_link` axes to the red wall points. It must show about 1.17 m. A
difference of several centimeters means `x_cm` is wrong.

**Check 3 – turning (`x_cm` / `y_cm`):** set *Fixed Frame* to `odom`
and, in the display "Laser scan (/scan)", set *Decay Time* to `10`. Now let
the robot **turn slowly on the spot** once (teleop key `j` or `l`). The walls
must stay **thin, sharp lines**. If they become thick bands or double lines,
`x_cm` / `y_cm` are wrong. Afterwards set *Decay Time* back to `0` and
*Fixed Frame* back to `map`.

> **Try it yourself** (how to start: [section 6.7](#67-using-the-notebooks)): [notebook 1](imdl_nav_ws/notebooks/01_laser_scan_and_lidar_position.ipynb)
> converts a scan from `laser` to `base_link` step by step and simulates
> Check 3 – with correct and wrong values side by side.

### 6.5 How big is the robot?

To drive around obstacles, Nav2 must know how much space the robot takes up.
This is also described in [config/robot.yaml](imdl_nav_ws/src/imdl_nav/config/robot.yaml),
sections `robot` and `navigation`.

#### Dimensions of the Create3

| Dimension | Value |
| --- | --- |
| Diameter of the round body | 34.2 cm → radius **17.1 cm** |
| Height (without add-ons) | about 9 cm |
| Distance between the drive wheels | about 23.5 cm |
| Turning point (`base_link`) | center of the round body |

The Create3 is round and turns around its center. That makes navigation easy:
if it fits somewhere, it can also turn there.

#### What you enter

```yaml
robot:
  radius_cm: 17.1           # Create3 body
  footprint_cm: []          # optional outline, see below
  safety_margin_cm: 2       # added all around

navigation:
  inflation_cm: 23          # keep-away zone around obstacles
  cost_scaling_factor: 12   # how fast the "cost" falls off inside that zone
  path_keep_away: 1.0       # how much the planner avoids paths near obstacles
```

| Value | Meaning | Used by Nav2 as |
| --- | --- | --- |
| `radius_cm` | radius of the robot if it is round | `robot_radius` of both costmaps |
| `footprint_cm` | outline of the robot if parts stick out of the circle (replaces `radius_cm`) | `footprint` of both costmaps |
| `safety_margin_cm` | extra margin all around the robot | added to the radius / `footprint_padding` |
| `inflation_cm` | up to this distance from obstacles the costmap has "costs"; the planner keeps the robot away from walls inside this zone | `inflation_radius` of both costmaps |
| `cost_scaling_factor` | how fast the cost falls off with distance inside the inflation zone (typical 3–20); larger = lower cost near walls = robot drives closer | `cost_scaling_factor` of both costmaps |
| `path_keep_away` | how strongly the planner avoids expensive cells near obstacles (typical 1–3); smaller = shorter paths closer to walls | `cost_travel_multiplier` of the Smac planner |

`navigation.launch.py` converts these values to meters and writes them into
the Nav2 parameters. It prints what it uses:
`Robot: radius 0.191 m (incl. margin), inflation 0.23 m, cost scaling 12, path keep-away 1, ...`.

#### When do you need `footprint_cm`?

Look at the robot **from above**. If everything you mounted (Jetson, plate,
lidar, cables) stays inside the round body, `radius_cm: 17.1` is right.

If something sticks out, Nav2 must know – otherwise the robot thinks it fits
through gaps where the add-on hits the wall. Then measure the outline as corner
points `[x, y]` in cm (from the robot center, x forward, y left), going around
the robot, e.g. a plate that sticks out 5 cm at the front and is 30 cm wide:

```yaml
robot:
  footprint_cm: [[22, 15], [22, -15], [-17, -15], [-17, 15]]
```

```
        +x
         ▲    (22,15) ┌───────────┐ (22,-15)
         │            │   front   │
    +y ◀─┼─           │     ●     │      ● = base_link
         │            │           │
              (-17,15)└───────────┘ (-17,-15)
```

The corner points must enclose the whole robot, including the round body.

#### How Nav2 uses the size

```
          inflation_cm (23 cm)
      ◀──────────────────────▶
   ███│▓▓▓▓▓▓▓▓│▒▒▒▒▒▒▒▒▒▒▒▒▒│░░░░░░░░░░░
   wall  lethal    expensive      free
      ◀─────────▶
      radius + safety margin (19 cm)
```

- **Lethal zone:** if the robot center comes closer to a wall than radius +
  safety margin (here 19 cm), the robot touches the wall. The planner never
  plans a path there and goals there are rejected.
- **Inflation zone:** between 19 cm and 23 cm the cost falls off
  (`cost_scaling_factor` decides how fast). The planner prefers paths through
  the middle of free space, and the controller slows down near walls.
- **Collision check:** the controller checks the footprint along the next
  part of the path and stops if it would collide (log message
  `detected collision ahead!`).

So there are two different questions:

- **Does the robot fit through?** Only radius + `safety_margin_cm` (or
  `footprint_cm`) decide this. `inflation_cm` does **not** make the robot fit
  through a narrower gap.
- **How willingly does it drive close to obstacles?** `inflation_cm` and
  `cost_scaling_factor` decide this – which path it takes and how fast it drives.

The map has 3 cm cells, so each wall can "grow" by up to one cell. In practice
a gap must be about **2 × (radius + margin) + 5–10 cm** wide.

Rules of thumb with the default values:

| Question | Answer |
| --- | --- |
| How close to a wall can a goal be? | robot center ≥ 19 cm from the wall; better ≥ 23 cm |
| How narrow can a gap be? | theoretically 2 × 19 cm = 38 cm; in practice about **45 cm** (map cells); below 2 × 23 cm = 46 cm the robot drives slowly and carefully |
| Robot keeps too much distance / drives slowly near walls? | reduce `inflation_cm` (never below radius + margin) and/or increase `cost_scaling_factor` (e.g. 15–20); paths too far from walls: reduce `path_keep_away` (minimum 1) |
| Robot does not fit through a gap that is wide enough? | reduce `safety_margin_cm` (e.g. to 0–1) – carefully! Check `footprint_cm` is not larger than needed |
| Robot touches walls? | increase `safety_margin_cm`, check `footprint_cm`; increase `inflation_cm` |

Change the values in `robot.yaml` on the **PC** and restart
`navigation.launch.py` – no rebuild needed. Watch the colored costmap zones in
RViz, or preview them with [notebook 2](imdl_nav_ws/notebooks/02_map_files.ipynb).

The robot size only matters for **navigation** (on the PC). SLAM does not use it.

> **Try it yourself** (how to start: [section 6.7](#67-using-the-notebooks)): [notebook 2](imdl_nav_ws/notebooks/02_map_files.ipynb),
> section 7, colors every cell of a map by what Nav2 thinks about it for the
> robot center (fine / expensive / lethal) – you see directly which gaps the
> robot can pass.

### 6.6 Connection test

On the PC:

```bash
ros2 topic list | grep Team1             # Create3 topics must be visible
ros2 topic hz /Team1/odom                # about 20 Hz
```

If you see nothing: check `ROS_DOMAIN_ID` everywhere (`echo $ROS_DOMAIN_ID`),
then run `ros2 daemon stop` and try again. More hints in
[chapter 12](#12-troubleshooting).

### 6.7 Using the notebooks

The folder [imdl_nav_ws/notebooks](imdl_nav_ws/notebooks/) contains three
**Jupyter notebooks**. A notebook is a document with text and small pieces of
Python code ("cells") that you run one by one and immediately see the result –
numbers or plots. They let you look **inside** the data that this tutorial
talks about. They do **not** replace the terminal steps (starting SLAM, Nav2,
teleop) – those always stay in terminals.

| Notebook | What you do | Best used with | Needs the robot? |
| --- | --- | --- | --- |
| [01 – laser scan and lidar position](imdl_nav_ws/notebooks/01_laser_scan_and_lidar_position.ipynb) | open a scan, turn distances into points, move them from `laser` to `base_link`, see what wrong `robot.yaml` values do | chapters 2, 3, section 6.4 | no; live: `robot.launch.py` on the Jetson |
| [02 – map files](imdl_nav_ws/notebooks/02_map_files.ipynb) | open `.yaml` + `.pgm`, pixels ↔ meters, which goals and gaps are reachable | section 6.5, chapter 8 | no; live: your own saved map |
| [03 – poses and goals](imdl_nav_ws/notebooks/03_poses_and_goals.ipynb) | quaternions, robot pose from TF and AMCL, send goals from Python, plot the driven path | chapters 3, 10 | sections 1–2 no; 3–5: `robot.launch.py` + `navigation.launch.py` |

#### Starting Jupyter

Jupyter runs on the **PC**, never on the Jetson. Start it from a terminal in
which ROS 2 and the workspace are sourced (with the `~/.bashrc` lines from 6.2
this is every new terminal):

```bash
cd ~/imdl_nav_ws/notebooks
jupyter notebook
```

A browser opens with the list of notebooks; click one to open it. The terminal
must stay open while you work – it is the Jupyter server. Stop it at the end
with **Ctrl-C** (twice) in that terminal.

*Docker:* type `nav_notebooks` in a container terminal and open the printed
link `http://127.0.0.1:8888/?token=...` in the browser on the PC.

#### Working with a notebook

1. Read the text, then click into the first code cell and press
   **Shift + Enter**. The cell runs, its result appears below it, and the next
   cell is selected. Go through the notebook from top to bottom.
2. The first code cell contains `LIVE = False`. Then the notebook uses the
   sample data in `notebooks/sample_data/` (a sample room and a scan) and works
   **without a robot** – e.g. at home.
3. To use the real robot, change it to `LIVE = True`, start what the table above
   says (e.g. `robot.launch.py` on the Jetson) and run the cells again.
4. Change numbers in the cells (e.g. a goal or a wrong lidar position) and run
   them again. You cannot break anything; *Kernel → Restart & Run All* starts
   from a clean state.
5. The **stop button (■)** interrupts a running cell. In notebook 3 it also
   cancels a running Nav2 goal – the robot stops.
6. Each notebook ends with **exercises**.

Good moments to use them:

- after section 6.4 → notebook 1 (understand the lidar position),
- after saving your first map (chapter 7) → notebook 2 with `LIVE = True`,
- after chapter 10 → notebook 3 (drive to goals from your own Python code).

More details: [notebooks/README.md](imdl_nav_ws/notebooks/README.md).

---

## 7. Practice 1: Building the map

### Overview: what runs where?

```
 ╔════════════════════════ JETSON (screen or SSH) ═══════════════════════════════╗
 ║  mapping.launch.py = robot.launch.py + slam_toolbox                          ║
 ║                                                                              ║
 ║  RPLidar ─USB─▶ sllidar_node ──/scan_raw──▶ scan_restamper ──/scan─────┐     ║
 ║                                                                        │     ║
 ║  /Team1/odom ──▶ odom_to_tf ──/tf: odom→base_link──────────────┐       │     ║
 ║   (from the Create3)                                           │       │     ║
 ║  lidar_tf ──/tf_static: base_link→laser────────────────────────┤       │     ║
 ║                                                                ▼       ▼     ║
 ║                                                          slam_toolbox        ║
 ║                                         /tf: map→odom ◀──────┤               ║
 ║                                         /map (every 2 s) ◀───┘               ║
 ╚══════════════════════════════════════════════════════════════════════════════╝
                │  Wi-Fi: all topics are visible everywhere automatically
                ▼
 ╔════════════════════════ PC ══════════════════════════════════════════════════╗
 ║  RViz  ◀── /map, /scan, /tf, /tf_static                                      ║
 ║  teleop_twist_keyboard ──/Team1/cmd_vel──▶ Create3 (wheels)                  ║
 ║  map_saver_cli  ◀── /map   ──▶ writes ~/maps/my_map.pgm + .yaml               ║
 ╚══════════════════════════════════════════════════════════════════════════════╝
```

| Terminal | Computer | Command |
| --- | --- | --- |
| J1 | Jetson | `ros2 launch imdl_nav mapping.launch.py` |
| P1 | PC | `ros2 launch imdl_nav rviz.launch.py` |
| P2 | PC | teleop (keyboard driving) |
| P3 | PC | checks, later saving the map |

(Docker users: P1–P3 are container terminals.)

---

### Step 1: Mark the start pose

**Where?** In the room, with tape.

Put the robot at its starting place and mark **position and heading** (bumper
= front) on the floor.

**Why?** Exactly this pose becomes the origin of the map: `x = 0, y = 0,
yaw = 0` (because `odom_to_tf` sets the odometry to zero when it starts, see
chapter 3). In RViz the map grows around the center of the view, where the
robot stands at the start. The map's x-axis points in the robot's heading at the start, the
y-axis to the left. Later we start navigation at the same place, so we don't
have to tell the robot where it is.

---

### Step 2: Start SLAM

**Where?** Jetson, terminal J1

```bash
ros2 launch imdl_nav mapping.launch.py
```

(The lidar position comes from `config/robot.yaml` – enter it first, see 6.4.
J1 prints it: `Lidar mounted at x=... (from robot.yaml)`.)

**What happens?** [mapping.launch.py](imdl_nav_ws/src/imdl_nav/launch/mapping.launch.py)
starts everything from `robot.launch.py` **on the Jetson** plus slam_toolbox:

| Node | Subscribes | Publishes | Job |
| --- | --- | --- | --- |
| `sllidar_node` | – (reads USB `/dev/ttyUSB0`) | `/scan_raw` (`LaserScan`, ~10 Hz, frame `laser`) | lidar driver |
| `scan_restamper` | `/scan_raw` | `/scan` (`LaserScan`) | fix time stamps (chapter 3) |
| `odom_to_tf` | `/Team1/odom` (`Odometry`, ~20 Hz) | `/tf`: `odom → base_link` | put odometry into the TF tree, starting at (0, 0, 0) |
| `lidar_tf` | – | `/tf_static`: `base_link → laser` | mounting position of the lidar (from `robot.yaml`) |
| `slam_toolbox` | `/scan`, `/tf`, `/tf_static` | `/map` (`OccupancyGrid`), `/tf`: `map → odom` | SLAM |

J1 shows `Odometry received, publishing odom -> base_link` and
`Registering sensor`. Then everything is running.

**Check** (in P3):

```bash
ros2 node list                         # the five nodes must appear
ros2 topic hz /scan_raw                # ~10 Hz – does the lidar data arrive?
ros2 topic hz /scan                    # ~10 Hz – is the restamper working?
ros2 topic echo /scan --once --field header   # frame_id: laser
ros2 topic info /scan --verbose        # publisher: scan_restamper, subscriber: slam_toolbox (+ RViz)
ros2 run tf2_ros tf2_echo base_link laser     # your lidar values from robot.yaml (6.4)
ros2 run tf2_ros tf2_echo map base_link       # at the start: (0, 0, 0)
```

---

### Step 3: Start RViz and check the lidar

**Where?** PC, terminal P1

```bash
ros2 launch imdl_nav rviz.launch.py
```

**What happens?** [rviz.launch.py](imdl_nav_ws/src/imdl_nav/launch/rviz.launch.py)
starts RViz **on the PC** with the view
[imdl_nav.rviz](imdl_nav_ws/src/imdl_nav/rviz/imdl_nav.rviz). It shows the map
(`/map`), the scan points in red (`/scan`), the TF axes, a **3D model of the
robot** and – later during navigation – costmaps, particles and the planned path.

The robot model is built from `robot.yaml` when RViz starts: the original
Create3 body plus the lidar as a black puck **at the position you entered**,
with a small **red nose** pointing in the lidar's 0-degree direction. So you
see at a glance whether `x_cm`, `y_cm` and `yaw_deg` look right. (The model is
published by a `robot_state_publisher` on the PC on `/robot_description`. It
adds the TF frames `lidar_model` and `lidar_model_nose` – they are only for
the picture; the real lidar frame is `laser`.)

> **RViz computes nothing!** It only subscribes to topics and draws them. If
> you close RViz, SLAM keeps running on the Jetson undisturbed.

**Now do the three lidar checks from [section 6.4](#checking-the-values-with-mappinglaunchpy-and-rviz-running-see-chapter-7)**
– at least Check 1 (direction). If something is wrong: stop J1 with Ctrl-C,
correct the values in `robot.yaml` and restart.

> If the map is shown in strange colors: the display "Map (/map)" already uses
> the color scheme `raw`. If that does not help:
> `LIBGL_ALWAYS_SOFTWARE=1 ros2 launch imdl_nav rviz.launch.py`

---

### Step 4: Drive the robot

**Where?** PC, terminal P2 (works on the Jetson as well)

If the robot is in its dock, undock first:

```bash
ros2 action send_goal /Team1/undock irobot_create_msgs/action/Undock "{}"
```

Then start teleop:

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=/Team1/cmd_vel
```

**What happens?** `teleop_twist_keyboard` turns key presses into
`geometry_msgs/msg/Twist` messages and publishes them on `/Team1/cmd_vel`
(again via remapping: `-r cmd_vel:=/Team1/cmd_vel`). The messages travel over
Wi-Fi to the Create3, which subscribes to this topic and turns the wheels.
Since topics are visible on every computer, it does not matter whether teleop
runs on the PC or on the Jetson.

```
   u   i   o      i = forward       , = backward
   j   k   l      j / l = turn      k = stop
   m   ,   .      u o m . = curves

   q / z  all faster / slower
   w / x  only straight faster / slower
   e / c  only turning faster / slower
```

**How to get a good map:**

1. First press **`z` about 6 times** → slow. Slow down turning with `c` as well.
2. Hold the key; the teleop terminal must be active (clicked).
3. Stop briefly before every change of direction.
4. Drive through the whole room, "look" into every corner.
5. **Finally return to the start mark** (loop closure!).
6. Watch RViz: the red scan points must lie on the black walls of the map. The
   map is updated every 2 s.

**Observe** (P3):

```bash
ros2 topic echo /Team1/cmd_vel                # your velocity commands, live
ros2 run tf2_ros tf2_echo map odom            # the SLAM correction – does it grow over time?
```

---

### Step 5: Save the map

**Where?** PC, terminal P3 – **while SLAM is still running!**

```bash
ros2 run nav2_map_server map_saver_cli -f ~/maps/my_map --free 0.196
```

Wait for `Map saved successfully`.

> **Why `--free 0.196`?** `map_saver_cli` stores unknown cells as the gray
> value 205. With the default `free_thresh: 0.25`, `map_server` would read that
> gray back as **free** when the map is loaded. `0.196` keeps unknown areas
> unknown. Notebook 2 shows this in detail. For an older map saved without the
> option, change `free_thresh` in its `.yaml` to `0.196` with a text editor.

**What happens?** `map_saver_cli` is a small node that runs **on the PC**. It
subscribes to `/map` once (the map travels over Wi-Fi from the Jetson to the
PC), converts the grid into an image and writes two files:

- `~/maps/my_map.pgm` – the image
- `~/maps/my_map.yaml` – its description

(Docker: inside the container `~/maps` is `/root/maps`, which is the same
folder as `~/maps` on the PC. You don't need to copy anything.)
More in [chapter 8](#8-what-is-stored-where).

Then stop SLAM: **Ctrl-C in J1**, stop teleop: **Ctrl-C in P2**.

> **Start over?** Stop `mapping.launch.py`, put the robot on the start mark,
> restart. slam_toolbox forgets everything that was not saved.

### Mapping another room (several maps)

Every start of `mapping.launch.py` begins with an **empty** map – slam_toolbox
remembers nothing from earlier runs. To map a new environment:

1. Stop everything (Ctrl-C): `navigation.launch.py` on the PC and
   `robot.launch.py` / `mapping.launch.py` on the Jetson.
2. Put a new start mark in the new room. This pose becomes (0, 0, 0) of the
   **new** map – every map has its own origin.
3. Repeat steps 2–5 of this chapter. Restart RViz so the old map disappears.
4. Save under a **new name** – the same name overwrites the old map:

   ```bash
   ros2 run nav2_map_server map_saver_cli -f ~/maps/lab_room --free 0.196
   ```

5. Later, pass the map you want to `navigation.launch.py` (chapter 10):
   `map:=$HOME/maps/lab_room.yaml`. Without `map:=...` it always loads
   `~/maps/my_map.yaml`.

`ls ~/maps` lists all saved maps (each is a `.pgm` + `.yaml` pair).

---

## 8. What is stored where?

### 8.1 The map files

**`my_map.pgm`** is a grayscale image (open it with an image viewer!):
white = free, black = wall, gray = unknown. One pixel is one cell (3 cm × 3 cm with
our `slam_toolbox.yaml`).

**`my_map.yaml`** explains how to read the image. Example: the sample map of the
notebooks, [sample_map.yaml](imdl_nav_ws/notebooks/sample_data/sample_map.yaml):

```yaml
image: sample_map.pgm       # the image that belongs to it (relative path!)
mode: trinary               # three states: free / occupied / unknown
resolution: 0.05            # meters per pixel (your own maps: 0.03)
origin: [-1.25, -1.75, 0]   # world coordinate (x, y, yaw) of the LOWER LEFT image corner
negate: 0                   # 0 = white is free
occupied_thresh: 0.65       # darker than 65 % → occupied
free_thresh: 0.196          # lighter than this → free (see "Why --free 0.196?")
```

> **Comprehension check:** `origin` is **not** the start pose of the robot.
> The start pose is `(0, 0)`. `origin` only says where the lower left corner of
> the image is in the world. With `origin: [-1.25, -1.75, 0]` the start pose is
> 1.25 m to the right of and 1.75 m above the lower left image corner – that is
> 25 pixels to the right and 35 pixels up.

> **Careful:** `.yaml` and `.pgm` belong together. If you rename the `.pgm`,
> you must change the `image:` line in the `.yaml`.

> **Try it yourself** (how to start: [section 6.7](#67-using-the-notebooks)): [notebook 2](imdl_nav_ws/notebooks/02_map_files.ipynb)
> opens both files with a few lines of Python, converts pixels to meters and
> checks which goals the robot can reach.

### 8.2 Optional: saving the SLAM graph

`map_saver_cli` only saves the **finished image**. slam_toolbox can also save
its whole **pose graph** (all nodes and scans) to continue mapping later. This
is done with a service call and is stored on the **Jetson**, because
slam_toolbox runs there:

```bash
ros2 service call /slam_toolbox/serialize_map slam_toolbox/srv/SerializePoseGraph "{filename: '/home/jetson/my_map'}"
```

This creates `my_map.posegraph` and `my_map.data`. For navigation in this
tutorial you only need `.pgm` + `.yaml`.

### 8.3 Overview: what is where?

| What | Where | Written / read by |
| --- | --- | --- |
| saved map (`.pgm`, `.yaml`) | PC `~/maps/` (Docker: `/root/maps/`, the same folder) | written by `map_saver_cli`, read by `map_server` |
| map **during** mapping | memory (RAM) of the Jetson, in the `slam_toolbox` process | lost on exit if not saved |
| pose graph (optional) | Jetson, path from the service call | slam_toolbox |
| source code (PC) | `~/imdl_nav_ws/src` (Docker: `~/imdl_slam_nav/imdl_nav_ws/src` = `/nav_ws/src`) | you |
| source code (Jetson) | `~/imdl_nav_ws/src` (copied via USB or `rsync`) | you |
| built package | `imdl_nav_ws/install/`, separately on each computer | `colcon build` / `nav_build` |
| robot namespace and geometry (lidar position, robot size) | [config/robot.yaml](imdl_nav_ws/src/imdl_nav/config/robot.yaml) (**identical** on Jetson and PC!) | `robot.launch.py` (Jetson), `navigation.launch.py` (PC) |
| SLAM parameters | [config/slam_toolbox.yaml](imdl_nav_ws/src/imdl_nav/config/slam_toolbox.yaml) (on the Jetson!) | slam_toolbox |
| AMCL and Nav2 parameters | [config/nav2.yaml](imdl_nav_ws/src/imdl_nav/config/nav2.yaml) (on the PC) | Nav2 |
| waypoints | [config/waypoints.yaml](imdl_nav_ws/src/imdl_nav/config/waypoints.yaml) (on the PC) | `waypoints` |
| log files | `~/.ros/log/` on **every** computer that runs nodes | all nodes |

> **Changes to the code:** the workspace exists twice – on the PC and on the
> Jetson. Files used by the Jetson (`robot.yaml`, `slam_toolbox.yaml`,
> `odom_to_tf.py`, `scan_restamper.py`) must be changed **on the Jetson** – or
> changed on the PC and copied again (USB or `rsync`, see 6.3).

> **Docker only:** everything in the container that is **not** under `/nav_ws`,
> `/ws` or `/root/maps` is lost when the container stops (e.g. packages
> installed with `apt install`). To keep them: add them to the
> [Dockerfile](docker/Dockerfile) and run `./run.sh --build`.

---

## 9. How do localization and navigation work?

With a finished map we no longer need SLAM. Now there are two new tasks:

1. **Localization** – "Where am I on the *known* map?" → **AMCL**
2. **Navigation** – "How do I get from here to the goal without hitting
   anything?" → **Nav2**

### 9.1 AMCL – the particle filter

AMCL (*Adaptive Monte Carlo Localization*) manages several hundred
**particles**. Every particle is a guess: "Maybe I am standing here, looking in
this direction."

```
 1. Start:    spread particles around the start pose
 2. Move:     if the robot drives 10 cm according to odometry, move all
              particles by 10 cm – plus some random noise.
 3. Weigh:    for every particle ask: "If I were standing HERE, would my scan
              match the map?" → good particles get a high weight.
 4. Select:   bad particles die, good ones are multiplied.
 5. Result:   the center of the particle cloud = estimated pose.
              → AMCL publishes the correction map → odom and /amcl_pose.
```

In RViz you see the particle cloud as green arrows ("AMCL particles").
Small cloud = confident, large cloud = unsure.

> **That's why the start pose matters:** AMCL only searches near its
> particles. If it starts at the wrong place, it may never find the right
> pose. With **2D Pose Estimate** in RViz you can reset the particles.

### 9.2 Nav2 – from the goal to the velocity command

Nav2 is a collection of nodes. Everything is controlled by a **behavior tree**
(a flow chart) in the `bt_navigator`:

```
 goal (x, y, yaw)
     │   action /navigate_to_pose  (from go_to, waypoints or "2D Goal Pose" in RViz)
     ▼
 bt_navigator ─── "plan a path" (2× per second) ───▶ planner_server (Smac 2D)
     │                                 A* search on the GLOBAL COSTMAP + smoothing
     │          ◀────── path /plan ────┘
     │
     ├── "follow the path" ──▶ controller_server (Regulated Pure Pursuit)
     │                          uses the LOCAL COSTMAP (3 m × 3 m, 2 cm cells)
     │                                │ cmd_vel_nav
     │                                ▼
     │                          velocity_smoother: limits acceleration and braking,
     │                          max. 0.18 m/s straight, 0.9 rad/s turning
     │                                │ /Team1/cmd_vel
     │                                ▼
     │                             Create3
     │
     └── when something goes wrong ──▶ behavior_server
                                        clear costmaps → spin a little (30°) →
                                        wait 1 s → plan again
```

The order of these steps is written in a **behavior tree**:
[behavior_trees/navigate.xml](imdl_nav_ws/src/imdl_nav/behavior_trees/navigate.xml)
(commented, worth a look).

**Smac 2D** searches the shortest path through the costmap cells (A*) and then
**smooths** it – no zigzag along the grid. Its parameter `path_keep_away` in
`robot.yaml` decides how much it avoids cells near obstacles.

**Regulated Pure Pursuit** works like a person following a path: it looks a
bit ahead (`lookahead_dist`, the "carrot") and steers towards that point. In
tight curves and near obstacles it slows down.

The **velocity smoother** makes the motion smooth: the robot never speeds up or
brakes harder than allowed (`max_accel`, `max_decel` in `nav2.yaml`).

### 9.3 Costmaps – where may the robot go?

A **costmap** is a map in which every cell has a "cost":

```
   wall  ███████████████
         ▓▓▓▓▓▓▓▓▓▓▓▓▓▓▓   ← "lethal": robot center here = collision
         ▒▒▒▒▒▒▒▒▒▒▒▒▒▒▒   ← inflation: expensive, better avoid
         ░░░░░░░░░░░░░░░
         (free, cheap)
```

| Costmap | Frame | Size | Content |
| --- | --- | --- | --- |
| **global** | `map` | whole map | saved map (static layer) + current lidar obstacles + inflation |
| **local** | `odom` | 3 m × 3 m, moves with the robot | current lidar obstacles + inflation |

The robot size (17.1 cm radius + 2 cm safety margin), the inflation (23 cm)
and the minimum lidar range (12 cm) come from
[robot.yaml](imdl_nav_ws/src/imdl_nav/config/robot.yaml) – see 6.5 for what they
mean and how to choose them. Goals closer than about **23 cm to a wall** are
often unreachable.

---

## 10. Practice 2: Driving to coordinates

### Overview: what runs where now?

```
 ╔══════════ JETSON: robot.launch.py ═══════════════╗
 ║ sllidar_node ─/scan_raw─▶ scan_restamper ──/scan─╫─────────────────────────┐
 ║ /Team1/odom ─▶ odom_to_tf ──/tf: odom→base_link──╫──────────────────┐      │
 ║ lidar_tf ──/tf_static: base_link→laser───────────╫──────────────────┤      │
 ╚══════════════════════════════════════════════════╝                  │      │
 ╔══════════ CREATE3 ═══════════════════════════════╗                  │      │
 ║ wheels ◀── /Team1/cmd_vel ◀──────────────────────╫────────┐         │      │
 ╚══════════════════════════════════════════════════╝        │         │      │
 ╔══════════ PC: navigation.launch.py ═══════════════════════╪═════════╪══════╪══╗
 ║                                                           │         ▼      ▼  ║
 ║  ~/maps/my_map.yaml ─▶ map_server ──/map──▶ AMCL ◀───────────── /tf, /scan    ║
 ║                                              │ /tf: map→odom                  ║
 ║                                              ▼                                ║
 ║  go_to / waypoints / RViz ──/navigate_to_pose──▶ bt_navigator                 ║
 ║                                     planner_server → controller_server ───────╫─┘
 ║  RViz                                                                         ║
 ╚═══════════════════════════════════════════════════════════════════════════════╝
```

**The big difference to mapping:** no SLAM runs on the Jetson anymore, only the
"body" nodes. Loading the map, localization and navigation run on the PC.

| Terminal | Computer | Command |
| --- | --- | --- |
| J1 | Jetson | `ros2 launch imdl_nav robot.launch.py` |
| P1 | PC | `ros2 launch imdl_nav rviz.launch.py` (or still running from mapping) |
| P2 | PC | `ros2 launch imdl_nav navigation.launch.py map:=$HOME/maps/my_map.yaml` |
| P3 | PC | sending goals |

---

### Step 1: Start only the robot nodes on the Jetson

**Where?** Jetson, J1 (`mapping.launch.py` must be stopped!)

```bash
ros2 launch imdl_nav robot.launch.py
```

(`robot.yaml` must be the same as during mapping!)

**What happens?** [robot.launch.py](imdl_nav_ws/src/imdl_nav/launch/robot.launch.py)
starts `sllidar_node`, `scan_restamper`, `odom_to_tf` and `lidar_tf` – the same
nodes as during mapping, just **without slam_toolbox**.

Check: `ros2 node list | grep slam_toolbox` must print **nothing**.

---

### Step 2: Put the robot on the start mark

Same place, same heading as when SLAM was started. Then the start pose is
`(0, 0, 0)` and AMCL knows right away where the robot is.

---

### Step 3: Start localization and navigation

**Where?** PC, P2

```bash
ros2 launch imdl_nav navigation.launch.py map:=$HOME/maps/my_map.yaml
```

Wait until `Managed nodes are active` appears (about 5–15 s). At the start it
prints the robot size it took from `robot.yaml`: `Robot: radius 0.191 m ...`.

**What happens?**
[navigation.launch.py](imdl_nav_ws/src/imdl_nav/launch/navigation.launch.py)
starts **on the PC**:

| Node | Job | Important topics |
| --- | --- | --- |
| `map_server` | loads `.yaml` + `.pgm` from disk | publishes `/map` |
| `amcl` | localization (chapter 9.1); starts with its particles at the start pose | subscribes `/scan`, `/map`, `/tf`, `/initialpose`; publishes `/tf` (`map → odom`), `/amcl_pose`, `/particle_cloud` |
| `planner_server` | plans the path | publishes `/plan` |
| `controller_server` | follows the path | subscribes `/Team1/odom`; publishes `cmd_vel_nav` |
| `behavior_server` | recovery: spin, wait | publishes `cmd_vel_nav` |
| `velocity_smoother` | limits acceleration and braking | subscribes `cmd_vel_nav`; publishes `/Team1/cmd_vel` |
| `bt_navigator` | sequencing ([behavior_trees/navigate.xml](imdl_nav_ws/src/imdl_nav/behavior_trees/navigate.xml)), offers the action `/navigate_to_pose` | subscribes `/goal_pose` (RViz) |
| `lifecycle_manager_navigation` | brings all nodes above up in the right order | – |

The parameters of all these nodes are in one file:
[nav2.yaml](imdl_nav_ws/src/imdl_nav/config/nav2.yaml). Every block at the left
margin is the name of a node. Read it once – it is commented in detail.

> **Lifecycle nodes:** Nav2 nodes start in the state "unconfigured" and only
> do something once the lifecycle manager activates them. Check:
> `ros2 lifecycle get /bt_navigator` → must be `active`.

---

### Step 4: Open RViz

**Where?** PC, terminal P1 – skip this step if RViz is still open from mapping.

```bash
ros2 launch imdl_nav rviz.launch.py
```

The same view as during mapping (chapter 7, step 3). Now, during navigation,
it also shows:

| Display | What you see |
| --- | --- |
| Map (/map) | the saved map, loaded by `map_server` |
| Laser scan (/scan) | the current lidar points – they must lie on the walls of the map |
| Robot model | the robot at the pose AMCL estimates |
| AMCL particles | green arrows: AMCL's guesses where the robot is |
| Global / local costmap | colored zones around obstacles (chapter 9.3) |
| Planned path (/plan) | orange line from the robot to the goal |

If the map does not appear: is `navigation.launch.py` running and did it print
`Managed nodes are active`? RViz shows the map only once `map_server` is active.

---

### Step 5: Check the localization in RViz

The red scan points must lie on the black walls of the map.

If not: choose the tool **2D Pose Estimate**, click on the robot's real
position and drag in its heading. RViz publishes this as
`geometry_msgs/msg/PoseWithCovarianceStamped` on `/initialpose`, and AMCL
spreads its particles again.

If you start somewhere other than the mark, you can also give the pose at
start-up (angle in **degrees**):

```bash
ros2 launch imdl_nav navigation.launch.py map:=$HOME/maps/my_map.yaml \
  initial_x:=0.5 initial_y:=-0.2 initial_yaw:=90
```

---

### Step 6: Send a goal

#### The coordinate system of the map

```
                 +y (left of the start)
                  ▲
                  │
                  │      ● goal (1.0, 0.5)
                  │
        ──────────┼──────────────▶ +x (heading at the start of SLAM)
                  │(0,0) = start mark
```

- Positions in **meters**.
- Heading (`yaw`) counter-clockwise: `0°` = +x, `90°` = +y, `180°` = −x,
  `−90°` = −y.

**Reading coordinates of a map point:** in RViz choose the tool
**Publish Point**, click on the map and run `ros2 topic echo /clicked_point`
in P3.

#### Way A: Click in RViz

Choose the tool **2D Goal Pose**, click on the goal and drag in the desired
final heading. RViz publishes a `geometry_msgs/msg/PoseStamped` on
`/goal_pose`, and `bt_navigator` takes it as the goal.

#### Way B: With our program `go_to`

**Where?** PC, P3

```bash
ros2 run imdl_nav go_to 1.0 0.5 90       # x = 1.0 m, y = 0.5 m, facing +y (90°)
```

Output:

```text
[nav_client]: Driving to x=1.00 m, y=0.50 m, yaw=90 deg
[nav_client]:   1.08 m to go
[nav_client]:   0.61 m to go
[nav_client]: Result: reached
```

**Ctrl-C** cancels the drive – the program tells Nav2 first, and the robot
stops.

#### Way C: Several points in a row

Enter the points in [waypoints.yaml](imdl_nav_ws/src/imdl_nav/config/waypoints.yaml):

```yaml
repeat: 1
waypoints:
  - {name: A,     x: 1.0, y:  0.0, yaw:   0}
  - {name: B,     x: 1.0, y:  0.5, yaw:  90}
  - {name: Start, x: 0.0, y:  0.0, yaw:   0}
```

and start:

```bash
ros2 run imdl_nav waypoints
ros2 run imdl_nav waypoints ~/maps/my_points.yaml    # your own file
```

#### Way D: Directly with the ROS command line

This does exactly the same as `go_to`, just without our program:

```bash
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
  "{pose: {header: {frame_id: map}, pose: {position: {x: 1.0, y: 0.5}, orientation: {z: 0.7071, w: 0.7071}}}}" \
  --feedback
```

### Side note: how does `go_to` work inside?

`go_to` and `waypoints` both use
[nav_client.py](imdl_nav_ws/src/imdl_nav/imdl_nav/nav_client.py). It is an
**action client**. An action has three parts:

| Part | Direction | For `NavigateToPose` |
| --- | --- | --- |
| **Goal** | client → server | the target pose |
| **Feedback** | server → client, continuously | e.g. `distance_remaining` |
| **Result** | server → client, at the end | status: `SUCCEEDED`, `ABORTED` or `CANCELED` |

The core in four steps:

```python
self.client = ActionClient(self, NavigateToPose, 'navigate_to_pose')    # 1. create client
self.client.wait_for_server()                                            # 2. wait for Nav2

goal = NavigateToPose.Goal()
goal.pose = make_pose(x, y, yaw_deg, ...)                                # 3. build the goal
send_future = self.client.send_goal_async(goal, feedback_callback=self.on_feedback)
rclpy.spin_until_future_complete(self, send_future)                      #    ... and send it

result_future = send_future.result().get_result_async()                  # 4. wait for the result
rclpy.spin_until_future_complete(self, result_future)
```

If you want your own logic ("drive to A, wait 5 s, drive to B"), copy
`waypoints.py` and change the loop – or try it interactively in
[notebook 3](imdl_nav_ws/notebooks/03_poses_and_goals.ipynb), which sends goals
from Python and plots the path the robot drove.

### Side note: why `z` and `w` instead of an angle?

ROS stores orientations as a **quaternion** `(x, y, z, w)`. This avoids
mathematical problems with 3D rotations. For a pure rotation about the
vertical axis (our case) it is simply:

```
x = 0,  y = 0,  z = sin(yaw / 2),  w = cos(yaw / 2)        (yaw in radians)
```

| yaw | Direction | z | w |
| --- | --- | --- | --- |
| 0° | +x | 0.0 | 1.0 |
| 90° (1.5708 rad) | +y | 0.7071 | 0.7071 |
| 180° (3.1416 rad) | −x | 1.0 | 0.0 |
| −90° (−1.5708 rad) | −y | −0.7071 | 0.7071 |

`go_to` computes this for you (function `make_pose` in `nav_client.py`).

### Emergency stop

1. Ctrl-C in the terminal that sent the goal (`go_to` / `waypoints`).
2. Ctrl-C in `navigation.launch.py` (P2).
3. Additionally send zero velocity:
   ```bash
   ros2 topic pub --rate 10 /Team1/cmd_vel geometry_msgs/msg/Twist "{}"
   ```
4. If in doubt: lift the robot.

---

## 11. Overview: all nodes and topics

### Topics

| Topic | Message type | Publisher (computer) | Subscriber | Rate |
| --- | --- | --- | --- | --- |
| `/scan_raw` | `sensor_msgs/msg/LaserScan` | `sllidar_node` (Jetson) | `scan_restamper` | ~10 Hz |
| `/scan` | `sensor_msgs/msg/LaserScan` | `scan_restamper` (Jetson) | slam_toolbox **or** AMCL + costmaps, RViz | ~10 Hz |
| `/Team1/odom` | `nav_msgs/msg/Odometry` | Create3 | `odom_to_tf` (Jetson), `controller_server` (PC) | ~20 Hz |
| `/cmd_vel_nav` | `geometry_msgs/msg/Twist` | `controller_server` / `behavior_server` (PC) | `velocity_smoother` | 20 Hz while driving |
| `/Team1/cmd_vel` | `geometry_msgs/msg/Twist` | teleop **or** `velocity_smoother` (PC) | Create3 | on demand |
| `/tf` | `tf2_msgs/msg/TFMessage` | `odom_to_tf` (odom→base_link, Jetson); slam_toolbox (Jetson) **or** AMCL (PC) (map→odom) | everyone who needs poses | ~20 Hz |
| `/tf_static` | `tf2_msgs/msg/TFMessage` | `lidar_tf` (base_link→laser, Jetson) | everyone | once (kept) |
| `/map` | `nav_msgs/msg/OccupancyGrid` | slam_toolbox (Jetson) **or** `map_server` (PC) | RViz, `map_saver_cli`, AMCL, global costmap | every 2 s or once |
| `/amcl_pose` | `geometry_msgs/msg/PoseWithCovarianceStamped` | AMCL (PC) | your code | when moving |
| `/particle_cloud` | `nav2_msgs/msg/ParticleCloud` | AMCL (PC) | RViz | when moving |
| `/initialpose` | `geometry_msgs/msg/PoseWithCovarianceStamped` | RViz "2D Pose Estimate" | AMCL | on click |
| `/goal_pose` | `geometry_msgs/msg/PoseStamped` | RViz "2D Goal Pose" | `bt_navigator` | on click |
| `/plan` | `nav_msgs/msg/Path` | `planner_server` (PC) | RViz | per plan |
| `/global_costmap/costmap`, `/local_costmap/costmap` | `nav_msgs/msg/OccupancyGrid` | Nav2 (PC) | RViz | 1–5 Hz |
| `/clicked_point` | `geometry_msgs/msg/PointStamped` | RViz "Publish Point" | you (`ros2 topic echo`) | on click |

### Actions

| Action | Type | Server | Client |
| --- | --- | --- | --- |
| `/navigate_to_pose` | `nav2_msgs/action/NavigateToPose` | `bt_navigator` (PC) | `go_to`, `waypoints`, `ros2 action send_goal` |
| `/Team1/undock` | `irobot_create_msgs/action/Undock` | Create3 | `ros2 action send_goal` |

### What runs when and where?

| | Mapping (practice 1) | Navigation (practice 2) |
| --- | --- | --- |
| **Create3** | odometry, wheels | odometry, wheels |
| **Jetson** | `mapping.launch.py`: lidar, `scan_restamper`, `odom_to_tf`, `lidar_tf`, **slam_toolbox** | `robot.launch.py`: lidar, `scan_restamper`, `odom_to_tf`, `lidar_tf` |
| **PC** | RViz, teleop, `map_saver_cli` | RViz, `navigation.launch.py`: `map_server`, **AMCL**, **Nav2** + `go_to` / `waypoints` |
| **Who publishes `map → odom`?** | slam_toolbox | AMCL |
| **Where does `/map` come from?** | live from slam_toolbox | from the file via `map_server` |

---

## 12. Troubleshooting

**Basic rule:** work your way from the sensor to the application. First check
that the raw data arrives (`/scan_raw`, `/Team1/odom`), then TF, then SLAM or
Nav2.

| Symptom | Check / fix |
| --- | --- |
| `package 'imdl_nav' not found` | Workspace not built or not sourced. `cd ~/imdl_nav_ws && colcon build --symlink-install && source install/setup.bash` (Docker: `nav_build`) |
| `package 'sllidar_ros2' not found` (Jetson) | Forgot `vcs import src < jetson.repos` (or the USB copy of `src/sllidar_ros2`); rebuild afterwards. |
| Build on the Jetson fails with paths of the PC | `build`/`install`/`log` were copied from the PC: `rm -rf build install log` and build again. |
| Lidar: `cannot bind to the specified serial port` | Lidar plugged in? `ls -l /dev/ttyUSB0`. User in group `dialout`? (`groups`) Correct baud rate (`serial_baudrate:=...`)? |
| `ssh` / `rsync`: `Connection timed out` or `No route to host` | The PC cannot reach the Jetson. Is the PC in the **same Wi-Fi** as the robot? Compare the first three numbers of `ip -4 -br addr` (PC) and `hostname -I` (Jetson) – e.g. `192.168.178.x` on both. Is the Jetson's IP still the same? Test with `ping JETSON_IP`. No common network: copy via USB stick (6.3). |
| `rsync`: `No such file or directory` | Wrong source folder. Native: `~/imdl_nav_ws/`, Docker setup: `~/imdl_slam_nav/imdl_nav_ws/` (with the `/` at the end). |
| PC sees no topics | `echo $ROS_DOMAIN_ID` is your team's ID on PC, Jetson and Create3 (6.1)? New terminal opened after changing it? Then `ros2 daemon stop`. Firewall on the PC: `sudo ufw allow from 192.168.178.0/24` |
| `odom_to_tf` never says "Odometry received" (keeps "Waiting for odometry on ...") | Namespace in `robot.yaml` different from the Create3's? `ros2 topic list \| grep odom` shows the real one (6.1). Otherwise: `ros2 topic hz /Team1/odom`; nothing? Wake the Create3 with its center button. |
| `tf2_echo`: `Invalid frame ID "base_link" ... frame does not exist` | Nobody publishes this frame: start `robot.launch.py` (or `mapping.launch.py`) in another terminal and keep it running. Same `ROS_DOMAIN_ID` in both terminals? `ros2 node list` must show `/lidar_tf` and `/odom_to_tf`. |
| Robot / map not in the center of RViz at the start of mapping; the map "grows" in a corner | The origin of the map is not where the robot stood. Is the newest `odom_to_tf.py` on the **Jetson** (copy it again, 6.3)? Its log must say `... counted as 0`. Restart `mapping.launch.py`. |
| Robot suddenly jumps on the map during navigation | `robot.launch.py` was restarted while navigating (odometry back to zero). Set **2D Pose Estimate** in RViz. |
| RViz: `Message Filter dropping message` | A link of the TF chain is missing. `ros2 run tf2_tools view_frames`. Is `mapping.launch.py` or `robot.launch.py` + `navigation.launch.py` running? |
| TF error "extrapolation into the future" | Clocks not synchronized. Compare: `ssh JETSON_USER@JETSON_IP 'date +%s.%N'; date +%s.%N` → difference < 0.1 s |
| Scan points appear behind / beside the robot | `yaw_deg` in `robot.yaml` wrong – see 6.4, Check 1. **Before** mapping. |
| Walls become thick or double when turning on the spot | `x_cm` / `y_cm` in `robot.yaml` wrong – see 6.4, Check 3. |
| `navigation.launch.py`: `inflation_cm ... must be larger than the robot size` | In `robot.yaml`, `inflation_cm` must be larger than radius (or footprint) + safety margin. |
| Map smeared, double walls | Drive more slowly, especially when turning. Lidar values in `robot.yaml` correct (6.4)? `odom_to_tf` running only once? (`ros2 node list`) |
| Teleop does not move the robot | Teleop terminal active? Remapping `cmd_vel:=/Team1/cmd_vel` forgotten or wrong namespace (`/Team2/...`)? Robot in the dock → undock first. |
| Nav2 reaches "active", but the robot never moves | Wrong namespace: Nav2 sends to the wrong `.../cmd_vel`. Check `namespace` in `robot.yaml` on the PC (6.1). |
| You see topics or a robot of **another team** | Same `ROS_DOMAIN_ID` as that team. Use your own ID (6.1) – and stop your nodes first! |
| `map_saver_cli` hangs or fails | Is SLAM still running? `ros2 topic info /map` must show a publisher. Does `~/maps` exist? (`mkdir -p ~/maps`) |
| Docker: saved map missing in `~/maps` | Container was started with `sudo`. Then `sudo docker cp imdl_nav:/root/maps/my_map.pgm ~/maps/` (same for `.yaml`). |
| `navigation.launch.py`: `Failed to load map` | Check the path: `ls $HOME/maps/my_map.yaml`. |
| Scan does not match the map | Robot not on the start mark? Set **2D Pose Estimate**. Is slam_toolbox still running? (`ros2 node list \| grep slam_toolbox` must print nothing). Same `robot.yaml` as during mapping? |
| `go_to`: "Nav2 does not answer" | Is `navigation.launch.py` running? `ros2 lifecycle get /bt_navigator` must be `active`. |
| Result `ABORTED` | Goal too close to a wall (keep ≥ 23 cm), goal outside the map, or localization wrong. Look at the log of `navigation.launch.py` to see why (rows below). |
| Robot starts "in an obstacle" / does not move at all | The lidar sees parts of the robot farther than 12 cm away. Look at the local costmap in RViz; increase `ignore_closer_than_cm` in `robot.yaml`. |
| Robot does not pass a gap that looks wide enough | Measure the gap in RViz (tool **Measure**): it needs ≈ 2 × (radius + margin) + 10 cm. Then look at the log of `navigation.launch.py`: `detected collision ahead!` → the robot really does not fit: reduce `safety_margin_cm` or check `footprint_cm`; `Failed to create plan` → no free path in the global costmap: same, or the gap is closed in the map; `Failed to make progress` / `Controller patience exceeded` → too slow near walls: reduce `inflation_cm` / increase `cost_scaling_factor` (6.5). |
| Robot touches walls or obstacles | Add-ons stick out of the round body → `footprint_cm`; increase `safety_margin_cm` (6.5). |
| Robot keeps turning at the goal | Localization jumps. Particle cloud large in RViz? → **2D Pose Estimate**. |

---

## 13. Exercises

### Comprehension questions

1. Which nodes run on the Jetson during mapping, which on the PC? Check your
   answer with `ros2 node list` and `ros2 node info <name>`.
2. Why must `mapping.launch.py` and `navigation.launch.py` never run at the
   same time? Which transform would be published twice?
3. What happens to the map if you stop `mapping.launch.py` **before** running
   `map_saver_cli`?
4. Your map has `resolution: 0.05` and the image is 120 × 80 pixels. How large
   is the mapped area in meters?
5. Why does AMCL need odometry, when it already has a map and the lidar?
6. Explain in your own words why `map → odom` and `odom → base_link` are
   separate.
7. What would happen if `odom_to_tf` used a "reliable" subscriber instead of
   "best effort"?
8. Why does `lidar_tf` belong on the Jetson and not on the PC?
9. The lidar sits 10 cm behind the robot center, but you entered `x_cm: 0`.
   The robot stands 1 m in front of a wall. What distance to the wall does the
   robot "believe" it has (center to wall)? What happens to the map when the
   robot turns on the spot?

### Practical exercises

(More exercises at the end of each [notebook](imdl_nav_ws/notebooks/README.md).)

1. **X-ray view:** open `rqt_graph` during mapping and sketch the graph. Mark
   which nodes run on which computer.
2. **Lidar position:** measure `x_cm`, `y_cm` and `yaw_deg` of your robot,
   enter them in `robot.yaml` and do the three checks in 6.4. Then deliberately
   enter `x_cm` wrong by 15 cm and repeat Check 3. What do you see?
3. **Robot size:** look at your robot from above and decide whether you need
   `footprint_cm` (6.5). Measure the narrowest gap in your room – will the
   robot pass it? Test it with `go_to`.
4. **Measuring drift:** after mapping, drive a few rounds and compare
   `ros2 run tf2_ros tf2_echo map odom` at the beginning and at the end. How
   large has the correction become?
5. **Map quality:** build two maps – one driven slowly, one fast. Compare the
   `.pgm` files in an image viewer.
6. **Coordinate detective:** measure a point in the room with a measuring tape
   (e.g. 1.5 m in front of the start mark, 0.5 m to the left). Predict its
   coordinate, check it with **Publish Point** and drive there with `go_to`.
   How accurately does the robot reach it?
7. **Patrol:** create your own waypoint file with a rectangle and let it be
   driven three times with `repeat: 3`.
8. **Disturbance:** put a box in the robot's way while it is driving. Watch
   the local costmap and the newly planned path in RViz.
9. **Understanding parameters:** in `nav2.yaml`, change `desired_linear_vel`
   to `0.10`; in `robot.yaml`, change `inflation_cm` to `45`. Restart
   `navigation.launch.py` (no rebuild needed!). What changes in the costmaps
   and in the paths?
10. **Your own node:** write a node `pose_printer` that subscribes to
   `/amcl_pose` and prints "x = …, y = …, heading = … degrees" once per second.
   Tip: copy `odom_to_tf.py` as a template, add the node to `setup.py` and
   rebuild. For the angle: `yaw = 2 * atan2(z, w)`.

---

## 14. Glossary

| Term | Explanation |
| --- | --- |
| **Action** | Job with feedback and result, e.g. `/navigate_to_pose`. |
| **AMCL** | Adaptive Monte Carlo Localization: particle filter that finds the robot on a known map. |
| **base_link** | Coordinate frame fixed to the robot center, x forward. |
| **Behavior tree** | Flow chart that decides in Nav2: plan, drive, on problems spin/wait/replan. |
| **Callback** | Function that ROS calls as soon as a new message arrives. |
| **colcon** | Tool that builds the packages of a workspace (`colcon build`). |
| **Costmap** | Map with a "cost" per cell; expensive near obstacles, forbidden on them. |
| **DDS** | The network layer below ROS 2; makes nodes find each other automatically. |
| **Docker container** | Isolated Linux environment with a fixed software setup; only needed if the PC has no ROS 2 Humble. |
| **Domain ID** | Number (`ROS_DOMAIN_ID`) that separates ROS networks. |
| **Footprint** | Outline of the robot seen from above; Nav2 uses it to check for collisions. |
| **Inflation** | "Inflating" obstacles in the costmap by a safety margin. |
| **laser** | Coordinate frame fixed to the lidar. |
| **Launch file** | Python file that starts several nodes with parameters. |
| **Lidar** | *Light Detection and Ranging*: measures distances with a spinning laser. |
| **Lifecycle node** | Node with states (unconfigured → inactive → active); common in Nav2. |
| **Loop closure** | SLAM recognizes a place it has visited and uses it to correct the whole path so far. |
| **map / odom** | Coordinate frames: `map` is fixed in the room, `odom` drifts with the wheel odometry. |
| **Message** | Data packet of a fixed type, e.g. `LaserScan`. |
| **Namespace** | Prefix for topics, e.g. `/Team1`. |
| **Node** | A running ROS program with one job. |
| **Occupancy grid** | Grid map: every cell is free / occupied / unknown. |
| **Odometry** | Pose estimate from wheel turns; good in the short term, drifts in the long term. |
| **Package** | Folder with related nodes, launch files and settings; described by `package.xml`. |
| **Pose** | Position (x, y, z) + orientation. |
| **Pose graph** | Internal SLAM structure: nodes (poses + scans) and edges (relative motions). |
| **QoS** | Quality of Service: e.g. *reliable* (every message arrives) or *best effort* (rather fast than complete). Publisher and subscriber must be compatible. |
| **Quaternion** | Representation of a rotation with four numbers (x, y, z, w). |
| **Regulated Pure Pursuit** | Controller that follows a point a bit ahead on the path and slows down in curves and near obstacles. |
| **Remapping** | Renaming a topic at start-up without changing the code. |
| **RViz** | Visualization program; only displays, computes nothing. |
| **Scan matching** | Shifting/rotating a new scan so that it fits the map best. |
| **SLAM** | Simultaneous Localization And Mapping: building a map and localizing in it at the same time. |
| **source** | `source install/setup.bash` makes the packages of a workspace known in the current shell. |
| **SSH** | Encrypted terminal connection to another computer. |
| **Static transform** | A TF transform that never changes, e.g. `base_link → laser`; published once on `/tf_static`. |
| **TF** | The ROS system that keeps track of all coordinate frames and their relations. |
| **Teleop** | Remote control by keyboard. |
| **Topic** | Named channel through which nodes exchange messages. |
| **Velocity smoother** | Nav2 node that limits acceleration and braking of the velocity commands. |
| **Workspace** | Folder with a `src/` directory full of packages, built by `colcon`. |
| **yaw** | Rotation angle about the vertical axis, positive counter-clockwise. |

---

## 15. Quick reference: all commands

Replace `/Team1` with your namespace. Docker: every PC terminal is a container
terminal (`cd ~/imdl_slam_nav/docker && ./run.sh`).

### Build a map

1.
source /opt/ros/humble/setup.bash
source ~/imdl_slam_nav/imdl_nav_ws/install/setup.bash


| # | Where | Command |
| --- | --- | --- |
| 1 | Jetson | `ros2 launch imdl_nav mapping.launch.py` |
| 2 | PC | `ros2 launch imdl_nav rviz.launch.py` |
| 3 | PC | `ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=/Team1/cmd_vel` |
| 4 | PC | `ros2 run nav2_map_server map_saver_cli -f ~/maps/my_map --free 0.196` |
| 5 | Jetson, PC | Ctrl-C in all terminals from 1 and 3 |

### Drive to coordinates

| # | Where | Command |
| --- | --- | --- |
| 1 | Jetson | `ros2 launch imdl_nav robot.launch.py` |
| 2 | PC | `ros2 launch imdl_nav rviz.launch.py` |
| 3 | PC | `ros2 launch imdl_nav navigation.launch.py map:=$HOME/maps/my_map.yaml` |
| 4 | PC | `ros2 run imdl_nav go_to 1.0 0.5 90` – or `ros2 run imdl_nav waypoints` – or **2D Goal Pose** in RViz |

### Other useful commands

| Where | Command | What for |
| --- | --- | --- |
| PC | `ros2 action send_goal /Team1/undock irobot_create_msgs/action/Undock "{}"` | leave the dock |
| PC | `ros2 topic pub --rate 10 /Team1/cmd_vel geometry_msgs/msg/Twist "{}"` | emergency stop |
| PC | `cd ~/imdl_nav_ws/notebooks && jupyter notebook` (Docker: `nav_notebooks`) | notebooks |
| PC | `rsync -av --exclude build --exclude install --exclude log ~/imdl_nav_ws/ JETSON_USER@JETSON_IP:~/imdl_nav_ws/` | copy changes to the Jetson |
| Jetson | `cd ~/imdl_nav_ws && colcon build --symlink-install` | rebuild after new files |
