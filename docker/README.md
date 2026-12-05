# ROS 2 Humble + Gazebo Classic 11 Image

This directory only builds the image. Docker is required.

```bash
./build.sh              # creates heha_humble:latest (about 5.9 GB)
./build.sh --no-cache   # arguments are passed on to docker build
```

## Files

| File | Purpose |
|---|---|
| `build.sh` | Build script; passes in the current user's UID/GID |
| `Dockerfile` | Image definition, including the entrypoint and environment scripts |

## Build process

1. Start from `osrf/ros:humble-desktop` (Ubuntu 22.04)
2. Install `gazebo` (11.10.2), `gazebo_ros_pkgs`, `gazebo_ros2_control`, `ros2_control` and development tools with apt
3. Install the dependencies of SCAN-Planner (including Gazebo Fortress for its Go2 model), ground_stack and heha_planner (OctoMap)
4. Create a `ros` user with the same UID/GID as the host user, so mounted sources do not become root-owned
5. Set up the entrypoint and `.bashrc`, so ROS 2 and Gazebo are ready to use inside the container

## Run example

Run from the repository root. Without an NVIDIA GPU, remove the `--gpus` line and the line with the two `-e` options below it.

```bash
xhost +si:localuser:$(id -un)
docker run -it --rm --init --network host --ipc host \
    --gpus all \
    -e NVIDIA_DRIVER_CAPABILITIES=all -e __GLX_VENDOR_LIBRARY_NAME=nvidia \
    -e DISPLAY -e QT_X11_NO_MITSHM=1 \
    -v /tmp/.X11-unix:/tmp/.X11-unix \
    -v heha_ws:/heha_ws \
    -v "$PWD/src:/heha_ws/src" \
    heha_humble:latest
```

The workspace is `/heha_ws`. Its build results stay in the Docker volume `heha_ws`.
