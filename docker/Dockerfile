# ROS 2 Humble (Ubuntu 22.04) + Gazebo Classic 11
FROM osrf/ros:humble-desktop

RUN apt-get update && apt-get install -y --no-install-recommends \
        # Gazebo Classic and its ROS 2 interface
        gazebo \
        ros-humble-gazebo-ros-pkgs \
        ros-humble-gazebo-ros2-control \
        # Common robot description / control packages
        ros-humble-xacro \
        ros-humble-joint-state-publisher-gui \
        ros-humble-ros2-control \
        ros-humble-ros2-controllers \
        ros-humble-teleop-twist-keyboard \
        # SCAN-Planner dependencies (Gazebo Fortress is used by its Go2 model)
        libarmadillo-dev \
        libglm-dev \
        ros-humble-gz-ros2-control \
        ros-humble-ros-gz-bridge \
        ros-humble-ros-gz-interfaces \
        ros-humble-ros-gz-sim \
        # ground_stack dependencies (curl and unzip fetch its environments)
        curl \
        ros-humble-joy \
        ros-humble-pcl-ros \
        unzip \
        # heha_planner dependencies
        ros-humble-octomap \
        ros-humble-octomap-msgs \
        ros-humble-octomap-rviz-plugins \
        # Development and graphics debugging tools
        bash-completion \
        build-essential \
        gdb \
        git \
        less \
        mesa-utils \
        python3-colcon-common-extensions \
        python3-rosdep \
        sudo \
        vim \
    && rm -rf /var/lib/apt/lists/*

# Match the host UID/GID so the mounted src does not end up with root-owned files,
# and so X11 can grant access by local user
ARG USER_UID=1000
ARG USER_GID=1000
RUN (getent group ${USER_GID} >/dev/null || groupadd -g ${USER_GID} ros) \
    && useradd -m -u ${USER_UID} -g ${USER_GID} -s /bin/bash ros \
    && echo 'ros ALL=(ALL) NOPASSWD:ALL' > /etc/sudoers.d/ros \
    && chmod 0440 /etc/sudoers.d/ros \
    && install -d -o ${USER_UID} -g ${USER_GID} /heha_ws /heha_ws/src

# ROS / Gazebo / workspace environment, shared by the entrypoint and .bashrc
COPY <<'EOF' /etc/ros_env.sh
source /opt/ros/humble/setup.bash
# Without this, gzclient crashes because it cannot find its resources
source /usr/share/gazebo/setup.sh
if [ -f /heha_ws/install/setup.bash ]; then
    source /heha_ws/install/setup.bash
fi
EOF

# Container entrypoint: load the environment, then run the given command
COPY --chmod=755 <<'EOF' /entrypoint.sh
#!/bin/bash
set -e
source /etc/ros_env.sh
exec "$@"
EOF

RUN echo 'source /etc/ros_env.sh' >> /home/ros/.bashrc

USER ros
WORKDIR /heha_ws
ENTRYPOINT ["/entrypoint.sh"]
CMD ["bash"]
