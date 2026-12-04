#!/bin/bash
# 构建 ROS 2 Humble + Gazebo Classic 镜像
# 用法: ./build.sh [docker build 的额外参数，如 --no-cache]
set -euo pipefail
cd "$(dirname "$(readlink -f "$0")")"

IMAGE="${IMAGE:-humble-gazebo-classic:latest}"

docker build \
    --build-arg USER_UID="$(id -u)" \
    --build-arg USER_GID="$(id -g)" \
    -t "$IMAGE" "$@" .

echo "构建完成: $IMAGE"
