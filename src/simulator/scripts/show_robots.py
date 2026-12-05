#!/usr/bin/env python3
"""Show all robots: as markers on /robots for RViz, and quadruped and aerial in Gazebo.

Only wheel is simulated in Gazebo. The models of the others follow their /<robot>/state_estimation
and have no collision shapes, so the lidar of wheel does not see them.
"""

import time

import rclpy
from gazebo_msgs.srv import SetEntityState, SpawnEntity
from nav_msgs.msg import Odometry, Path
from rclpy.node import Node
from visualization_msgs.msg import Marker, MarkerArray

# Colour, and boxes (size, centre) relative to the pose of the robot
SHAPES = {
    "wheel": ((0.9, 0.1, 0.1), [((0.6, 0.5, 0.3), (0, 0, -0.5)), ((0.05, 0.05, 0.35), (0, 0, -0.18))]),
    "quadruped": ((1.0, 0.7, 0.0), [((0.55, 0.2, 0.14), (0, 0, -0.08)), ((0.1, 0.12, 0.1), (0.3, 0, -0.04))]
            + [((0.05, 0.05, 0.26), (x, y, -0.27)) for x in (-0.2, 0.2) for y in (-0.12, 0.12)]),
    "aerial": ((0.1, 0.5, 1.0), [((0.2, 0.2, 0.1), (0, 0, 0)), ((0.5, 0.05, 0.03), (0, 0, 0.05)),
                                ((0.05, 0.5, 0.03), (0, 0, 0.05))]),
}


def sdf(robot):
    colour, boxes = SHAPES[robot]
    rgba = " ".join(map(str, colour)) + " 1"
    visuals = "".join(
        f'<visual name="v{i}"><pose>{" ".join(map(str, centre))} 0 0 0</pose><geometry><box>'
        f'<size>{" ".join(map(str, size))}</size></box></geometry><material>'
        f"<ambient>{rgba}</ambient><diffuse>{rgba}</diffuse></material></visual>"
        for i, (size, centre) in enumerate(boxes))
    return (f'<sdf version="1.6"><model name="{robot}"><static>true</static>'
            f'<link name="link">{visuals}</link></model></sdf>')


class ShowRobots(Node):
    def __init__(self):
        super().__init__("show_robots")
        self.poses = {}
        self.spawned = set()
        self.pending = {}
        robots = self.declare_parameter("robots", [""]).value
        for robot in robots:
            self.create_subscription(
                Odometry, f"/{robot}/state_estimation",
                lambda msg, robot=robot: self.poses.__setitem__(robot, msg.pose.pose), 5)
        self.markers = self.create_publisher(MarkerArray, "/robots", 5)
        self.create_timer(0.05, self.show_in_rviz)
        if "wheel" in robots:  # otherwise Gazebo is not running
            # the planned path is in the vehicle frame, which has the prefix wheel/ in /tf
            self.path = self.create_publisher(Path, "/wheel/planned_path", 5)
            self.create_subscription(Path, "/wheel/path", self.on_path, 5)
            self.spawn = self.create_client(SpawnEntity, "/spawn_entity")
            self.move = self.create_client(SetEntityState, "/set_entity_state")
            self.create_timer(0.05, self.show_in_gazebo)

    def on_path(self, msg):
        msg.header.frame_id = "wheel/vehicle"
        self.path.publish(msg)

    def marker(self, robot, number, kind, pose):
        marker = Marker(type=kind, ns=robot, id=number)
        marker.header.frame_id = "map"
        marker.pose.position.x = pose.position.x
        marker.pose.position.y = pose.position.y
        marker.pose.position.z = pose.position.z
        marker.pose.orientation = pose.orientation
        marker.color.r, marker.color.g, marker.color.b = SHAPES[robot][0]
        marker.color.a = 1.0
        return marker

    def show_in_rviz(self):
        array = MarkerArray()
        for robot, pose in self.poses.items():
            for i, (size, centre) in enumerate(SHAPES[robot][1]):
                marker = self.marker(robot, i, Marker.CUBE, pose)
                q = pose.orientation  # rotate the centre of the box: v + 2 q x (q x v + w v)
                x, y, z = map(float, centre)
                a = (q.y * z - q.z * y + q.w * x, q.z * x - q.x * z + q.w * y,
                     q.x * y - q.y * x + q.w * z)
                marker.pose.position.x += x + 2.0 * (q.y * a[2] - q.z * a[1])
                marker.pose.position.y += y + 2.0 * (q.z * a[0] - q.x * a[2])
                marker.pose.position.z += z + 2.0 * (q.x * a[1] - q.y * a[0])
                marker.scale.x, marker.scale.y, marker.scale.z = map(float, size)
                array.markers.append(marker)
            label = self.marker(robot, 100, Marker.TEXT_VIEW_FACING, pose)
            label.pose.position.z += 0.6
            label.scale.z = 0.4
            label.text = robot
            array.markers.append(label)
        self.markers.publish(array)

    def call(self, robot, client, request, timeout):
        self.pending[robot] = (client, client.call_async(request), time.monotonic() + timeout)

    def show_in_gazebo(self):
        for robot, pose in self.poses.items():
            if robot == "wheel":
                continue
            if robot in self.pending:
                client, future, deadline = self.pending[robot]
                if future.done():
                    if client is self.move and not future.result().success:
                        self.spawned.discard(robot)  # not in Gazebo
                elif time.monotonic() < deadline:
                    continue
                else:  # the reply can get lost right after the service was discovered
                    client.remove_pending_request(future)
                del self.pending[robot]
            if robot not in self.spawned:
                if self.spawn.service_is_ready():
                    self.spawned.add(robot)
                    self.call(robot, self.spawn, SpawnEntity.Request(
                        name=robot, xml=sdf(robot), initial_pose=pose), 5.0)
            elif self.move.service_is_ready():
                request = SetEntityState.Request()
                request.state.name = robot
                request.state.pose = pose
                self.call(robot, self.move, request, 1.0)


def main():
    rclpy.init()
    try:
        rclpy.spin(ShowRobots())
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass


if __name__ == "__main__":
    main()
