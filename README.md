# public_heha

Navigation and exploration for several robot types (ROS 2 Humble).

| Robot | Status |
|---|---|
| `dog` (Unitree Go2) | Kinematic simulation only; flat ground and low steps, no stairs yet |
| `car` | Gazebo Classic, kinematic simulation only |
| `drone` | Kinematic simulation only, no flight dynamics |

## Layout

- `docker/`: builds the `heha_humble` image
- `src/navigation_stack/`: one navigation stack per robot
  - `quadruped_stack/`: [our fork](https://github.com/tangjingfan/quadruped_stack) of [SCAN-Planner](https://github.com/wuyi2121/SCAN-Planner), as a git submodule (`ros2-community` branch)
  - `ground_stack/`: [our fork](https://github.com/tangjingfan/ground_stack) of CMU's [autonomous exploration development environment](https://github.com/HongbiaoZ/autonomous_exploration_development_environment), as a git submodule (`humble` branch)
  - `aerial_stack/`: [our fork](https://github.com/tangjingfan/aerial_stack) of [EGO-Planner](https://github.com/ZJU-FAST-Lab/ego-planner-swarm), as a git submodule (`ros2_version` branch)
- `src/planner/`: exploration planners (planned)
- `src/environments/`: simulation environments shared by every stack
- `src/simulator/`: top-level launch file and the start pose of each robot

## Interface

Every stack uses the same topics, so an exploration planner works with any robot:

| | Topic | Type | |
|---|---|---|---|
| in | `/state_estimation` | `nav_msgs/Odometry` | pose of `sensor` in `map`, twist in the body frame |
| in | `/registered_scan` | `sensor_msgs/PointCloud2` | in `map`, reliable QoS |
| in | `/way_point` | `geometry_msgs/PointStamped` | in `map`; only the drone uses its height |
| out | `/cmd_vel` | `geometry_msgs/TwistStamped` | in `vehicle`; car: x, yaw; dog: x, y, yaw; drone: x, y, z, yaw |

`/speed`, `/stop` and `/joy` only work with the car.

## Usage

```bash
git clone --recursive https://github.com/tangjingfan/public_heha.git
cd public_heha
./docker/build.sh
```

Start the container with the `docker run` example in [docker/README.md](docker/README.md).
Add `-v heha_ws:/ws` to it to keep the build output between runs. Then, inside the container:

```bash
cd /ws
# Once: about 480 MB of environments
./src/environments/download_environments.sh

colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

Pick a robot (`dog`, `car` or `drone`) and an environment (`campus`, `forest`, `garage`, `indoor` or `tunnel`):

```bash
ros2 launch heha_simulator simulator.launch.py robot:=dog environment:=garage
ros2 launch heha_simulator simulator.launch.py robot:=car environment:=garage
ros2 launch heha_simulator simulator.launch.py robot:=drone environment:=garage
```

- Set a goal with the waypoint tool in RViz (it keeps the current height), or publish it on `/way_point`.
- Dog and drone: `rviz:=false` runs without a window.
- Car: `gazebo_gui:=true` also opens the Gazebo window.
- Start poses are in `src/simulator/config/start_poses.yaml`; build again after changing them.
