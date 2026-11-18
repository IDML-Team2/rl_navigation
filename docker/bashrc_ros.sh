# Sourced by every interactive shell in the container.
source /opt/ros/humble/setup.bash

# Must match the Jetson and the Create3.
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-2}"
export ROS_LOCALHOST_ONLY=0
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp

# Build the workspace (imdl_nav_ws, mounted as /nav_ws) and source it.
nav_build() {
    (cd /nav_ws && colcon build --symlink-install --packages-select imdl_nav imdl_rl_nav "$@") \
        && source /nav_ws/install/setup.bash
}

# Notebooks; open the printed http://127.0.0.1:8888/... link in the browser on the PC.
nav_notebooks() {
    jupyter notebook --allow-root --no-browser --ip=127.0.0.1 --notebook-dir=/nav_ws/notebooks "$@"
}

# Driving in the enclosure, see docs/BEDIENUNG.md
gehege_start() { ros2 launch imdl_nav gehege.launch.py start:="${1:-A}" controller:="${2:-rl}"; }
fahre() { ros2 run imdl_nav drive "$@"; }
gehege_gui() { ros2 run imdl_nav gui "$@"; }
gehege_steuern() { ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=/Robi2/cmd_vel; }
gehege_karte_speichern() {
    ros2 run nav2_map_server map_saver_cli -f /root/maps/gehege --free 0.196 \
        --ros-args -p save_map_timeout:=20.0 \
        && ros2 run imdl_nav calibrate_marks /root/maps/gehege.yaml
}

# RL training: the whole repo is mounted as /rl_navigation.
alias rl_cd='cd /rl_navigation/training'
alias rl_tensorboard='tensorboard --logdir /rl_navigation/training/runs --host 127.0.0.1'
alias rl_watch='python3 /rl_navigation/training/watch.py'

if [ -f /nav_ws/install/setup.bash ]; then
    source /nav_ws/install/setup.bash
else
    echo "Workspace not built yet: run 'nav_build'"
fi
