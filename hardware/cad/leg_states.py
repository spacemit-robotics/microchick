#!/usr/bin/env python3
"""Publish loop-consistent joint states for the chick URDF (rviz2 preview).

The 4-bar is closed in params.leg_pose: one input (axle height) gives
hip, knee and shoulder. The base is placed so the wheels touch z = 0.
"""
import math
import os

import rclpy
import rclpy.executors
from geometry_msgs.msg import TransformStamped
from rclpy.node import Node
from sensor_msgs.msg import JointState
from tf2_ros import TransformBroadcaster

import params as P  # noqa: E402

PERIOD = float(os.environ.get("CHICK_PERIOD", "6.0"))     # s per crouch -> extend -> crouch


class Anim(Node):
    def __init__(self):
        super().__init__("chick_leg_states")
        self.pub = self.create_publisher(JointState, "joint_states", 10)
        self.tf = TransformBroadcaster(self)
        self.t0 = self.get_clock().now().nanoseconds * 1e-9
        self.create_timer(1.0 / 30.0, self.tick)

    def tick(self):
        now = self.get_clock().now()
        t = now.nanoseconds * 1e-9 - self.t0
        a = 0.5 - 0.5 * math.cos(2 * math.pi * t / PERIOD)
        z = P.Z_CROUCH + (P.Z_EXT - P.Z_CROUCH) * a
        q = P.joint_angles(P.leg_pose(z))
        wheel = -t * 1.5
        js = JointState()
        js.header.stamp = now.to_msg()
        names, pos = [], []
        for s in ("l", "r"):
            names += [f"hip_{s}", f"knee_{s}", f"shoulder_{s}", f"wheel_{s}"]
            pos += [q["hip"], q["knee"], q["shoulder"], wheel]
        js.name, js.position = names, pos
        self.pub.publish(js)
        tr = TransformStamped()
        tr.header.stamp = now.to_msg()
        tr.header.frame_id = "world"
        tr.child_frame_id = "base_root"
        tr.transform.translation.z = (P.R_WHEEL - z) / 1000.0
        tr.transform.rotation.w = 1.0
        self.tf.sendTransform(tr)


def main():
    rclpy.init()
    try:
        rclpy.spin(Anim())
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass


if __name__ == "__main__":
    main()
