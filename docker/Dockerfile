# ROS 2 Humble (Ubuntu 22.04) + Gazebo Classic 11
FROM osrf/ros:humble-desktop

RUN apt-get update && apt-get install -y --no-install-recommends \
        # Gazebo Classic 及 ROS 2 接口
        gazebo \
        ros-humble-gazebo-ros-pkgs \
        ros-humble-gazebo-ros2-control \
        # 常用的机器人描述 / 控制包
        ros-humble-xacro \
        ros-humble-joint-state-publisher-gui \
        ros-humble-ros2-control \
        ros-humble-ros2-controllers \
        ros-humble-teleop-twist-keyboard \
        # 开发与图形调试工具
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

# 使用与宿主机相同的 UID/GID，避免挂载的 src 出现 root 属主的文件，
# 同时让 X11 能按本地用户身份放行
ARG USER_UID=1000
ARG USER_GID=1000
RUN (getent group ${USER_GID} >/dev/null || groupadd -g ${USER_GID} ros) \
    && useradd -m -u ${USER_UID} -g ${USER_GID} -s /bin/bash ros \
    && echo 'ros ALL=(ALL) NOPASSWD:ALL' > /etc/sudoers.d/ros \
    && chmod 0440 /etc/sudoers.d/ros \
    && install -d -o ${USER_UID} -g ${USER_GID} /ws /ws/src

# ROS / Gazebo / 工作区环境，由 entrypoint 和 .bashrc 共用
COPY <<'EOF' /etc/ros_env.sh
source /opt/ros/humble/setup.bash
# 不加载它 gzclient 会因找不到资源而崩溃
source /usr/share/gazebo/setup.sh
if [ -f /ws/install/setup.bash ]; then
    source /ws/install/setup.bash
fi
EOF

# 容器入口：加载环境后执行传入的命令
COPY --chmod=755 <<'EOF' /entrypoint.sh
#!/bin/bash
set -e
source /etc/ros_env.sh
exec "$@"
EOF

RUN echo 'source /etc/ros_env.sh' >> /home/ros/.bashrc

USER ros
WORKDIR /ws
ENTRYPOINT ["/entrypoint.sh"]
CMD ["bash"]
