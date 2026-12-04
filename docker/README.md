# ROS 2 Humble + Gazebo Classic 11 镜像

本目录只负责构建镜像，需要 Docker。

```bash
./build.sh              # 生成 humble-gazebo-classic:latest（约 5.5 GB）
./build.sh --no-cache   # 参数会传给 docker build
```

## 文件

| 文件 | 作用 |
|---|---|
| `build.sh` | 构建脚本，传入当前用户的 UID/GID |
| `Dockerfile` | 镜像定义，包含容器入口和环境加载脚本 |

## 构建过程

1. 以 `osrf/ros:humble-desktop`（Ubuntu 22.04）为基础
2. 用 apt 安装 `gazebo`（11.10.2）、`gazebo_ros_pkgs`、`gazebo_ros2_control`、`ros2_control` 和开发工具
3. 创建与宿主机 UID/GID 相同的用户 `ros`，挂载的源码不会变成 root 属主
4. 设置入口和 `.bashrc`，进入容器即可直接使用 ROS 2 和 Gazebo

## 运行示例

在仓库根目录执行（没有 NVIDIA 显卡时去掉 `--gpus` 和后面两个 `-e` 参数所在的行）：

```bash
xhost +si:localuser:$(id -un)
docker run -it --rm --init --network host --ipc host \
    --gpus all \
    -e NVIDIA_DRIVER_CAPABILITIES=all -e __GLX_VENDOR_LIBRARY_NAME=nvidia \
    -e DISPLAY -e QT_X11_NO_MITSHM=1 \
    -v /tmp/.X11-unix:/tmp/.X11-unix \
    -v "$PWD/src:/ws/src" \
    humble-gazebo-classic:latest
```
