"""Top-level launch: run the robots and their navigation stacks in a shared environment.

ros2 launch heha_simulator simulator.launch.py                        # all three together
ros2 launch heha_simulator simulator.launch.py robot:=quadruped       # only one of them
ros2 launch heha_simulator simulator.launch.py gazebo_gui:=true       # also open the Gazebo window

The robots are wheel, quadruped and aerial. The building has three floors: wheel stays on the first,
aerial on the second, and quadruped takes the stairs.

Every robot has the same interface, in a namespace with its name:
  in:  /<robot>/state_estimation (nav_msgs/Odometry), /<robot>/registered_scan (PointCloud2, map
       frame), /<robot>/way_point (geometry_msgs/PointStamped)
  out: /<robot>/cmd_vel (geometry_msgs/TwistStamped)
The map frame is shared, the other frames are called <robot>/sensor and so on in /tf.

The environments come from heha_environments, the start poses from config/start_poses.yaml.
Arguments of the stacks' own launch files can be added too.
"""

import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, GroupAction, IncludeLaunchDescription,
                            OpaqueFunction, SetEnvironmentVariable)
from launch.launch_description_sources import (FrontendLaunchDescriptionSource,
                                               PythonLaunchDescriptionSource)
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, PushRosNamespace, SetRemap

GLOBAL_MAP = "/map_generator/global_cloud"

# The nodes of the ground stack use absolute names, which a namespace does not change
WHEEL_TOPICS = [
    "added_obstacles", "check_obstacle", "cloud_clearing", "cmd_vel", "explored_areas",
    "explored_volume", "free_paths", "joy", "map_clearing", "navigation_boundary", "overall_map",
    "path", "registered_scan", "runtime", "sensor_scan", "speed", "state_estimation",
    "state_estimation_at_scan", "stop", "terrain_map", "terrain_map_ext", "time_duration",
    "trajectory", "traveling_distance", "way_point",
]


def include(package, launch_file, source=PythonLaunchDescriptionSource, **arguments):
    return IncludeLaunchDescription(
        source(os.path.join(get_package_share_directory(package), "launch", launch_file)),
        launch_arguments=[(name, str(value)) for name, value in arguments.items()])


def in_namespace(robot, topics=()):
    """Put all nodes that follow into the namespace of a robot."""
    return [PushRosNamespace(robot)] + [
        SetRemap(f"/{topic}", f"/{robot}/{topic}") for topic in ("tf", "tf_static", *topics)]


def vehicle_frame():
    """The sensor frame comes from the simulated lidar, cmd_vel is in the vehicle frame."""
    return Node(package="tf2_ros", executable="static_transform_publisher",
                name="vehicle_frame", arguments=["--frame-id", "sensor",
                                                 "--child-frame-id", "vehicle"])


def quadruped(cloud, start):
    """quadruped_stack (SCAN-Planner): simulates its lidar on the environment's point cloud."""
    return [
        include("scan_planner", "run.launch.py",
                use_pcd_map="true", pcd_map_file=cloud, global_map=GLOBAL_MAP,
                init_x=start["x"], init_y=start["y"], init_z=start["z"]),
        vehicle_frame(),
    ]


def aerial(cloud, start):
    """aerial_stack (EGO-Planner), with the lidar simulation of the quadruped stack."""
    return [
        include("ego_planner", "aerial.launch.py",
                **{name: start[name] for name in ("min_z", "max_z") if name in start}),
        Node(package="heha_simulator", executable="drone_sim.py", name="drone_sim",
             output="screen", parameters=[start]),
        Node(package="local_sensing_node", executable="pcl_render_node", name="pcl_render_node",
             output="log",
             parameters=[
                 os.path.join(get_package_share_directory("scan_planner"),
                              "config", "simulator.yaml"),
                 {"pcd_map_file": cloud}],
             remappings=[("global_map", GLOBAL_MAP), ("body_pose", "state_estimation"),
                         ("cloud", "registered_scan")]),
        vehicle_frame(),
    ]


def wheel(environments, environment, start, gui):
    """ground_stack (CMU): loads the environment's model in Gazebo Classic."""
    def xml(package, **arguments):
        return include(package, f"{package}.launch", FrontendLaunchDescriptionSource, **arguments)

    model_path = os.pathsep.join(
        filter(None, [environments, os.environ.get("GAZEBO_MODEL_PATH")]))
    return [
        SetEnvironmentVariable("GAZEBO_MODEL_PATH", model_path),
        SetEnvironmentVariable("ENVIRONMENTS_DIR", environments),
        xml("local_planner", goalX=start["x"], goalY=start["y"]),
        xml("terrain_analysis"),
        xml("terrain_analysis_ext"),
        xml("sensor_scan_generation"),
        xml("visualization_tools", world_name=environment),
        Node(package="joy", executable="joy_node", name="joy_node", output="log",
             parameters=[{"deadzone": 0.12, "autorepeat_rate": 0.0}]),
        include("vehicle_simulator", "vehicle_simulator.launch", world_name=environment,
                world=os.path.join(environments, environment, f"{environment}.world"),
                vehicleX=start["x"], vehicleY=start["y"],
                terrainZ=start["z"], vehicleYaw=start["yaw"],
                gui=gui),
    ]


def setup(context):
    def value(name):
        return LaunchConfiguration(name).perform(context)

    environment = value("environment")
    robots = ["wheel", "quadruped", "aerial"] if value("robot") == "all" else [value("robot")]
    environments = os.path.join(get_package_share_directory("heha_environments"), "meshes")
    if not os.path.isdir(os.path.join(environments, environment)):
        raise RuntimeError(f"Environment '{environment}' is missing, build heha_environments first")
    cloud = os.path.join(environments, environment, "preview", "pointcloud.pcd")
    config = os.path.join(get_package_share_directory("heha_simulator"), "config")
    with open(os.path.join(config, "start_poses.yaml")) as f:
        start = {robot: poses[environment] for robot, poses in yaml.safe_load(f).items()}

    actions = [
        Node(package="map_generator", executable="map_pub", name="map_pub",
             namespace="map_generator", output="screen",
             parameters=[{"file_name": cloud, "frame_id": "map", "downsample_res": 0.1}]),
        Node(package="heha_simulator", executable="tf_merge.py", name="tf_merge",
             output="screen", parameters=[{"robots": robots}]),
        Node(package="heha_simulator", executable="show_robots.py", name="show_robots",
             output="screen", parameters=[{"robots": robots}]),
    ]
    if value("rviz") == "true":
        actions.append(Node(package="rviz2", executable="rviz2", name="rviz2", output="log",
                            arguments=["-d", os.path.join(config, "robots.rviz")]))
    if "quadruped" in robots:
        actions.append(GroupAction(
            in_namespace("quadruped", ["quad_0/lidar_pose"]) + quadruped(cloud, start["quadruped"])))
    if "aerial" in robots:
        actions.append(GroupAction(
            in_namespace("aerial", ["quad_0/lidar_pose"]) + aerial(cloud, start["aerial"])))
    if "wheel" in robots:
        # Last and not in a group: vehicle_simulator.launch starts a node after a delay, when the
        # settings of a group would already be gone
        actions += in_namespace("wheel", WHEEL_TOPICS)
        actions += wheel(environments, environment, start["wheel"], value("gazebo_gui"))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("robot", default_value="all", choices=["all", "wheel", "quadruped", "aerial"]),
        DeclareLaunchArgument("environment", default_value="building", choices=["building"]),
        DeclareLaunchArgument("rviz", default_value="true", choices=["true", "false"]),
        DeclareLaunchArgument("gazebo_gui", default_value="false", choices=["true", "false"]),
        OpaqueFunction(function=setup),
    ])
