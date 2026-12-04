"""Top-level launch: run the navigation stack of one robot in a shared environment, with RViz.

ros2 launch heha_simulator simulator.launch.py robot:=dog
ros2 launch heha_simulator simulator.launch.py robot:=car
ros2 launch heha_simulator simulator.launch.py robot:=drone

The building has three floors: the car stays on the first, the drone on the second, and the dog
takes the stairs.

Every stack has the same interface:
  in:  /state_estimation (nav_msgs/Odometry), /registered_scan (PointCloud2, map frame),
       /way_point (geometry_msgs/PointStamped)
  out: /cmd_vel (geometry_msgs/TwistStamped)

The environments come from heha_environments, the start poses from config/start_poses.yaml.
Arguments of the stack's own launch file can be added too, e.g. gazebo_gui:=true
"""

import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction,
                            SetEnvironmentVariable)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def include(package, launch_file, **arguments):
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory(package), "launch", launch_file)),
        launch_arguments=[(name, str(value)) for name, value in arguments.items()])


def point_cloud(environments, environment):
    return os.path.join(environments, environment, "preview", "pointcloud.pcd")


def vehicle_frame():
    """The sensor frame comes from the simulated lidar, /cmd_vel is in the vehicle frame."""
    return Node(package="tf2_ros", executable="static_transform_publisher",
                name="vehicle_frame", arguments=["--frame-id", "sensor",
                                                 "--child-frame-id", "vehicle"])


def dog(environments, environment, start, rviz):
    """quadruped_stack (SCAN-Planner): simulates its lidar on the environment's point cloud."""
    actions = [include(
        "scan_planner", "run.launch.py",
        use_pcd_map="true",
        pcd_map_file=point_cloud(environments, environment),
        init_x=start["x"], init_y=start["y"], init_z=start["z"]), vehicle_frame()]
    if rviz:
        actions.append(include("scan_planner", "rviz.launch.py"))
    return actions


def car(environments, environment, start, rviz):
    """ground_stack (CMU): loads the environment's meshes in Gazebo Classic."""
    if not rviz:
        raise RuntimeError("robot:=car always starts RViz, rviz:=false is not supported")
    model_path = os.pathsep.join(
        filter(None, [environments, os.environ.get("GAZEBO_MODEL_PATH")]))
    return [
        SetEnvironmentVariable("GAZEBO_MODEL_PATH", model_path),
        SetEnvironmentVariable("ENVIRONMENTS_DIR", environments),
        # the launch file for indoor environments, with our own world
        include("vehicle_simulator", "system_indoor.launch", world_name=environment,
                world=os.path.join(environments, environment, f"{environment}.world"),
                vehicleX=start["x"], vehicleY=start["y"],
                terrainZ=start["z"], vehicleYaw=start["yaw"]),
    ]


def drone(environments, environment, start, rviz):
    """aerial_stack (EGO-Planner), with the lidar simulation of the quadruped stack."""
    cloud = point_cloud(environments, environment)
    actions = [
        include("ego_planner", "aerial.launch.py",
                **{name: start[name] for name in ("min_z", "max_z") if name in start}),
        Node(package="heha_simulator", executable="drone_sim.py", name="drone_sim",
             output="screen", parameters=[start]),
        Node(package="map_generator", executable="map_pub", name="map_pub",
             namespace="map_generator", output="screen",
             parameters=[{"file_name": cloud, "frame_id": "map", "downsample_res": 0.1}]),
        Node(package="local_sensing_node", executable="pcl_render_node", name="pcl_render_node",
             output="log",
             parameters=[
                 os.path.join(get_package_share_directory("scan_planner"),
                              "config", "simulator.yaml"),
                 {"pcd_map_file": cloud}],
             remappings=[("global_map", "/map_generator/global_cloud"),
                         ("body_pose", "/state_estimation"),
                         ("cloud", "/registered_scan")]),
        vehicle_frame(),
    ]
    if rviz:
        actions.append(Node(
            package="rviz2", executable="rviz2", name="rviz2", output="log",
            arguments=["-d", os.path.join(get_package_share_directory("heha_simulator"),
                                          "config", "drone.rviz")]))
    return actions


ROBOTS = {"dog": dog, "car": car, "drone": drone}


def setup(context):
    def value(name):
        return LaunchConfiguration(name).perform(context)

    robot, environment = value("robot"), value("environment")
    environments = os.path.join(get_package_share_directory("heha_environments"), "meshes")
    if not os.path.isdir(os.path.join(environments, environment)):
        raise RuntimeError(f"Environment '{environment}' is missing, "
                           "build heha_environments first")
    poses = os.path.join(
        get_package_share_directory("heha_simulator"), "config", "start_poses.yaml")
    with open(poses) as f:
        start = yaml.safe_load(f)[robot][environment]
    return ROBOTS[robot](environments, environment, start, value("rviz") == "true")


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("robot", default_value="dog", choices=list(ROBOTS)),
        DeclareLaunchArgument("environment", default_value="building", choices=["building"]),
        DeclareLaunchArgument("rviz", default_value="true", choices=["true", "false"]),
        OpaqueFunction(function=setup),
    ])
