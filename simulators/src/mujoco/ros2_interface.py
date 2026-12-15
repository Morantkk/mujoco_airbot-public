from __future__ import annotations

from dataclasses import dataclass

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState


@dataclass(frozen=True)
class MuJoCoRos2TopicConfig:
    joint_names: list[str]
    gripper_names: list[str]
    joint_cmd_topic: str
    gripper_cmd_topic: str
    joint_states_topic: str
    gripper_states_topic: str


class MuJoCoRos2Interface(Node):
    """MuJoCo 仿真 ROS2 通信接口。"""

    def __init__(
        self,
        topic_config: MuJoCoRos2TopicConfig,
    ) -> None:
        if not rclpy.ok():
            rclpy.init(args=None)

        super().__init__("mujoco_sim_interface")
        self._joint_names = list(topic_config.joint_names)
        self._gripper_names = list(topic_config.gripper_names)

        self._latest_joint_cmd = [0.0] * len(self._joint_names)
        self._latest_gripper_cmd = [0.0] * len(self._gripper_names)

        self._joint_cmd_sub = self.create_subscription(
            JointState,
            topic_config.joint_cmd_topic,
            self._on_joint_cmd,
            10,
        )
        self._gripper_cmd_sub = self.create_subscription(
            JointState,
            topic_config.gripper_cmd_topic,
            self._on_gripper_cmd,
            10,
        )

        self._joint_states_pub = self.create_publisher(
            JointState,
            topic_config.joint_states_topic,
            10,
        )
        self._gripper_states_pub = self.create_publisher(
            JointState,
            topic_config.gripper_states_topic,
            10,
        )

    def _on_joint_cmd(self, msg: JointState) -> None:
        if list(msg.name) != self._joint_names:
            self.get_logger().warning(
                "Ignore joint_cmd: expected joint names %s, got %s"
                % (self._joint_names, list(msg.name))
            )
            return

        if len(msg.position) != len(self._joint_names):
            self.get_logger().warning(
                "Ignore joint_cmd: expected %d values, got %d"
                % (len(self._joint_names), len(msg.position))
            )
            return

        self._latest_joint_cmd = [float(value) for value in msg.position]

    def _on_gripper_cmd(self, msg: JointState) -> None:
        if list(msg.name) != self._gripper_names:
            self.get_logger().warning(
                "Ignore gripper_cmd: expected gripper names %s, got %s"
                % (self._gripper_names, list(msg.name))
            )
            return

        if len(msg.position) != len(self._gripper_names):
            self.get_logger().warning(
                "Ignore gripper_cmd: expected %d values, got %d"
                % (len(self._gripper_names), len(msg.position))
            )
            return

        self._latest_gripper_cmd = [float(value) for value in msg.position]

    def spin_once(self) -> None:
        rclpy.spin_once(self, timeout_sec=0.0)

    def get_latest_joint_cmd(self) -> list[float]:
        return list(self._latest_joint_cmd)

    def get_latest_gripper_cmd(self) -> list[float]:
        return [float(value) for value in self._latest_gripper_cmd]

    def publish_joint_states(self, values: list[float]) -> None:
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = list(self._joint_names)
        msg.position = [float(value) for value in values]
        self._joint_states_pub.publish(msg)

    def publish_gripper_states(self, values: list[float]) -> None:
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = list(self._gripper_names)
        msg.position = [float(value) for value in values]
        self._gripper_states_pub.publish(msg)

    def close(self) -> None:
        self.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
