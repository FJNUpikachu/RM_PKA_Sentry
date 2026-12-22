#!/usr/bin/env python3
"""Publish zero joint states for pb2025 simulation_robot without requiring joint_state_publisher."""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState


JOINT_NAMES = [
    "front_left_wheel_joint",
    "front_right_wheel_joint",
    "rear_left_wheel_joint",
    "rear_right_wheel_joint",
    "gimbal_yaw_joint",
    "gimbal_pitch_joint",
]


class StaticJointStatePublisher(Node):
    def __init__(self) -> None:
        super().__init__("loopback_joint_state_publisher")
        self.pub = self.create_publisher(JointState, "joint_states", 10)
        self.timer = self.create_timer(0.1, self._publish)

    def _publish(self) -> None:
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = JOINT_NAMES
        msg.position = [0.0] * len(JOINT_NAMES)
        self.pub.publish(msg)


def main() -> None:
    rclpy.init()
    node = StaticJointStatePublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
