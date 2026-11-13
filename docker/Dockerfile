# ROS 2 Humble environment for the PC side (RViz, Nav2, saving maps, notebooks,
# RL training).
# Only needed on PCs WITHOUT ROS 2 Humble. Start it with ./run.sh.
FROM osrf/ros:humble-desktop

ENV DEBIAN_FRONTEND=noninteractive
ENV ROS_DOMAIN_ID=1

RUN apt-get update && apt-get install -y --no-install-recommends \
    ros-humble-navigation2 \
    ros-humble-slam-toolbox \
    ros-humble-teleop-twist-keyboard \
    ros-humble-robot-state-publisher \
    ros-humble-irobot-create-description \
    ros-humble-irobot-create-msgs \
    ros-humble-rmw-fastrtps-cpp \
    ros-humble-tf2-tools \
    ros-humble-rqt-graph \
    python3-colcon-common-extensions \
    python3-numpy \
    python3-yaml \
    python3-matplotlib \
    python3-tk \
    jupyter-notebook \
    git \
    rsync \
    python3-pip \
    python3-scipy \
 && rm -rf /var/lib/apt/lists/*

# Reinforcement learning (training/ folder). CPU-only PyTorch is enough for the
# small policy network. numpy<2: ROS 2 Humble is built against numpy 1.x.
RUN pip3 install --no-cache-dir "numpy<2" \
 && pip3 install --no-cache-dir torch==2.4.1 --index-url https://download.pytorch.org/whl/cpu \
 && pip3 install --no-cache-dir "numpy<2" "gymnasium>=0.29.1,<1.1" "stable-baselines3>=2.3,<2.5" \
        tensorboard pytest

COPY bashrc_ros.sh /etc/imdl_bashrc.sh
RUN echo "source /etc/imdl_bashrc.sh" >> /root/.bashrc

WORKDIR /nav_ws
