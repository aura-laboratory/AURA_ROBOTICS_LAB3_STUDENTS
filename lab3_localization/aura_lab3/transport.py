"""Shared ROS message and quality-of-service helpers."""
import numpy as np
from geometry_msgs.msg import PoseStamped
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

RETAINED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                      reliability=ReliabilityPolicy.RELIABLE)


def stamped_pose(x, y, yaw, stamp):
    msg = PoseStamped()
    msg.header.frame_id = "map"
    msg.header.stamp = stamp
    msg.pose.position.x, msg.pose.position.y = float(x), float(y)
    msg.pose.orientation.z = float(np.sin(yaw / 2))
    msg.pose.orientation.w = float(np.cos(yaw / 2))
    return msg
