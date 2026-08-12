#!/usr/bin/env python3
"""Topic-only adapter for the robot's lidar pose; it never commands the robot."""

import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSHistoryPolicy, QoSProfile
from rclpy.qos import QoSReliabilityPolicy


class UnitreePoseBridgeNode(Node):
    def __init__(self):
        super().__init__("unitree_pose_bridge_node")
        self.declare_parameter("input_topic", "/utlidar/robot_pose")
        self.declare_parameter("output_topic", "/unitree/odom")
        self.declare_parameter("expected_input_frame", "odom")
        self.declare_parameter("output_frame", "unitree_odom")
        self.declare_parameter("child_frame", "unitree_base_link")
        self.declare_parameter("require_source_stamp", True)
        self._expected_input_frame = str(self.get_parameter("expected_input_frame").value)
        self._output_frame = str(self.get_parameter("output_frame").value)
        self._child_frame = str(self.get_parameter("child_frame").value)
        self._require_source_stamp = bool(self.get_parameter("require_source_stamp").value)
        qos = QoSProfile(reliability=QoSReliabilityPolicy.RELIABLE,
                         durability=QoSDurabilityPolicy.VOLATILE,
                         history=QoSHistoryPolicy.KEEP_LAST, depth=10)
        self._publisher = self.create_publisher(
            Odometry, str(self.get_parameter("output_topic").value), qos)
        self.create_subscription(PoseStamped,
                                 str(self.get_parameter("input_topic").value),
                                 self._on_pose, qos)

    def _on_pose(self, message):
        if message.header.frame_id != self._expected_input_frame:
            self.get_logger().error("input frame mismatch")
            return
        if self._require_source_stamp and not (message.header.stamp.sec or message.header.stamp.nanosec):
            self.get_logger().error("source pose has zero timestamp")
            return
        output = Odometry()
        output.header = message.header
        output.header.frame_id = self._output_frame
        output.child_frame_id = self._child_frame
        output.pose.pose = message.pose
        self._publisher.publish(output)


def main(args=None):
    rclpy.init(args=args)
    node = UnitreePoseBridgeNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
