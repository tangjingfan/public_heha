#!/bin/bash
# Build the ROS 2 Humble + Gazebo Classic image
# Usage: ./build.sh [extra docker build arguments, e.g. --no-cache]
set -euo pipefail
cd "$(dirname "$(readlink -f "$0")")"

IMAGE="${IMAGE:-heha_humble:latest}"

docker build \
    --build-arg USER_UID="$(id -u)" \
    --build-arg USER_GID="$(id -g)" \
    -t "$IMAGE" "$@" .

echo "Build complete: $IMAGE"
