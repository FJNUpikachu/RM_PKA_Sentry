#!/usr/bin/env python3
"""Publish joint states for pb2025 simulation_robot in Loopback mode, syncing virtual gimbal yaw/pitch."""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64


JOINT_NAMES = [
    "front_left_wheel_joint",
    "front_right_wheel_joint",
    "rear_left_wheel_joint",
    "rear_right_wheel_joint",
    "gimbal_yaw_joint",
    "gimbal_pitch_joint",
]


class LoopbackJointStatePublisher(Node):
    def __init__(self) -> None:
        super().__init__("loopback_joint_state_publisher")
        self.gimbal_yaw = 0.0
        self.gimbal_pitch = 0.0

        self.pub = self.create_publisher(JointState, "joint_states", 10)
        self.sub_yaw = self.create_subscription(
            Float64, "sim_gimbal/yaw", self._on_gimbal_yaw, 10
        )
        self.sub_pitch = self.create_subscription(
            Float64, "sim_gimbal/pitch", self._on_gimbal_pitch, 10
        )
        # 25 Hz smooth joint state publishing for RViz 3D gimbal rotation
        self.timer = self.create_timer(0.04, self._publish)

    def _on_gimbal_yaw(self, msg: Float64) -> None:
        self.gimbal_yaw = float(msg.data)

    def _on_gimbal_pitch(self, msg: Float64) -> None:
        self.gimbal_pitch = float(msg.data)

    def _publish(self) -> None:
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = JOINT_NAMES
        msg.position = [
            0.0,
            0.0,
            0.0,
            0.0,
            self.gimbal_yaw,
            self.gimbal_pitch,
        ]
        self.pub.publish(msg)


def main() -> None:
    rclpy.init()
    node = LoopbackJointStatePublisher()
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
