#!/usr/bin/env python3
"""Kinematic drone: follows /cmd_vel with a short lag and publishes /state_estimation.

There are no flight dynamics and no collisions.
"""

import math

import rclpy
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node

DT = 0.01
LAG = 0.15  # time constant of the velocity response, seconds
TIMEOUT = 0.5  # hover when no command arrives for this long, seconds


class DroneSim(Node):
    def __init__(self):
        super().__init__("drone_sim")
        self.position = [self.declare_parameter(name, 0.0).value for name in ("x", "y", "z")]
        self.yaw = self.declare_parameter("yaw", 0.0).value
        self.velocity = [0.0] * 4  # forward, left, up, yaw rate
        self.command = [0.0] * 4
        self.command_time = self.get_clock().now()
        self.publisher = self.create_publisher(Odometry, "/state_estimation", 5)
        self.create_subscription(TwistStamped, "/cmd_vel", self.on_command, 5)
        self.create_timer(DT, self.step)

    def on_command(self, msg):
        linear, angular = msg.twist.linear, msg.twist.angular
        self.command = [linear.x, linear.y, linear.z, angular.z]
        self.command_time = self.get_clock().now()

    def step(self):
        now = self.get_clock().now()
        if (now - self.command_time).nanoseconds > TIMEOUT * 1e9:
            self.command = [0.0] * 4
        self.velocity = [v + (c - v) * DT / LAG for v, c in zip(self.velocity, self.command)]

        forward, left, up, yaw_rate = self.velocity
        cos, sin = math.cos(self.yaw), math.sin(self.yaw)
        self.position[0] += (cos * forward - sin * left) * DT
        self.position[1] += (sin * forward + cos * left) * DT
        self.position[2] += up * DT
        self.yaw = math.remainder(self.yaw + yaw_rate * DT, 2.0 * math.pi)

        odom = Odometry()
        odom.header.stamp = now.to_msg()
        odom.header.frame_id = "map"
        odom.child_frame_id = "sensor"
        pose, twist = odom.pose.pose, odom.twist.twist
        pose.position.x, pose.position.y, pose.position.z = self.position
        pose.orientation.z = math.sin(self.yaw / 2.0)
        pose.orientation.w = math.cos(self.yaw / 2.0)
        twist.linear.x, twist.linear.y, twist.linear.z = forward, left, up
        twist.angular.z = yaw_rate
        self.publisher.publish(odom)


def main():
    rclpy.init()
    try:
        rclpy.spin(DroneSim())
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass


if __name__ == "__main__":
    main()
