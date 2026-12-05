#!/usr/bin/env python3
"""Merge the transforms of all robots into /tf.

Every stack uses the same frame names, so each robot has its own /<robot>/tf. Here the frames get
the name of the robot as a prefix, for example quadruped/sensor. Only the map frame is shared.
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from tf2_msgs.msg import TFMessage

DYNAMIC = QoSProfile(depth=100)
STATIC = QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL)


def prefixed(robot, frame):
    frame = frame.lstrip("/")
    return frame if frame == "map" else f"{robot}/{frame}"


class TfMerge(Node):
    def __init__(self):
        super().__init__("tf_merge")
        self.static = {}  # a late subscriber only gets the last message, so it has to be complete
        self.tf = self.create_publisher(TFMessage, "/tf", DYNAMIC)
        self.tf_static = self.create_publisher(TFMessage, "/tf_static", STATIC)
        for robot in self.declare_parameter("robots", [""]).value:
            self.create_subscription(
                TFMessage, f"/{robot}/tf",
                lambda msg, robot=robot: self.tf.publish(self.rename(robot, msg)), DYNAMIC)
            self.create_subscription(
                TFMessage, f"/{robot}/tf_static",
                lambda msg, robot=robot: self.on_static(self.rename(robot, msg)), STATIC)

    @staticmethod
    def rename(robot, msg):
        for transform in msg.transforms:
            transform.header.frame_id = prefixed(robot, transform.header.frame_id)
            transform.child_frame_id = prefixed(robot, transform.child_frame_id)
        return msg

    def on_static(self, msg):
        self.static.update({t.child_frame_id: t for t in msg.transforms})
        self.tf_static.publish(TFMessage(transforms=list(self.static.values())))


def main():
    rclpy.init()
    try:
        rclpy.spin(TfMerge())
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass


if __name__ == "__main__":
    main()
