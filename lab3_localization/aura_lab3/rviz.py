"""RViz scene and viewer for the global localization lab."""

import subprocess
from contextlib import contextmanager
from pathlib import Path

import numpy as np
from geometry_msgs.msg import Point
from aura_lab3_msgs.msg import ParticleCloud, SensorFrame
from geometry_msgs.msg import PoseStamped
from message_filters import SimpleFilter, Subscriber, TimeSynchronizer
from nav_msgs.msg import Path as PlannedPath
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from std_msgs.msg import ColorRGBA
from visualization_msgs.msg import Marker

from .inspection import print_topic_snapshot
from .transport import RETAINED

LIKELIHOOD_COLORS = (
    ColorRGBA(r=0.30, g=0.19, b=0.13, a=1.0),
    ColorRGBA(r=0.66, g=0.24, b=0.06, a=1.0),
    ColorRGBA(r=0.96, g=0.37, b=0.05, a=1.0),
    ColorRGBA(r=1.0, g=0.65, b=0.10, a=1.0),
    ColorRGBA(r=1.0, g=0.88, b=0.30, a=1.0),
)


def points(positions, z):
    return [Point(x=float(x), y=float(y), z=z) for x, y in positions]


class Scene:
    def __init__(self, node, retained):
        self.prediction_pub = node.create_publisher(
            Marker, "/lab3/prediction", retained
        )
        self.estimate_pub = node.create_publisher(Marker, "/lab3/estimated_pose_marker", retained)
        self.truth_pub = node.create_publisher(Marker, "/lab3/ground_truth", retained)

        self.beams_pub = node.create_publisher(Marker, "/lab3/beams", retained)
        self.path_pub = node.create_publisher(Marker, "/lab3/planned_path", retained)

    def marker(self, kind, namespace, marker_id=0):
        msg = Marker()
        msg.header.frame_id = "map"
        msg.ns = namespace
        msg.id = marker_id
        msg.type = kind
        msg.pose.orientation.w = 1.0
        return msg

    def publish_path(self, route):
        msg = self.marker(Marker.LINE_STRIP, "planned_path")
        msg.points = points(
            ((p.pose.position.x, p.pose.position.y) for p in route.poses), 0.04
        )
        msg.scale.x = 0.08
        msg.color = ColorRGBA(r=0.05, g=0.80, b=0.12, a=1.0)
        self.path_pub.publish(msg)

    def publish_beams(self, pose, scan, stamp):
        ranges = np.asarray(scan.ranges)
        hits = np.isfinite(ranges)
        lengths = np.where(hits, ranges, scan.range_max)
        angles = (
            pose[2] + scan.angle_min + np.arange(len(ranges)) * scan.angle_increment
        )
        tips = pose[:2] + lengths[:, None] * np.column_stack(
            (np.cos(angles), np.sin(angles))
        )
        lines = np.stack((np.broadcast_to(pose[:2], tips.shape), tips), axis=1)
        msg = self.marker(Marker.LINE_LIST, "scan_beams")
        msg.header.stamp = stamp
        msg.scale.x = 0.025
        msg.color.a = 1.0
        hit_color = ColorRGBA(r=0.95, g=0.15, b=0.08, a=1.0)
        miss_color = ColorRGBA(r=0.20, g=0.36, b=0.90, a=1.0)
        msg.points = points(lines.reshape(-1, 2), 0.19)
        for hit in hits:
            color = hit_color if hit else miss_color
            msg.colors.extend((color, color))
        self.beams_pub.publish(msg)

    def publish_particles(self, poses, likelihood):
        msg = self.marker(Marker.LINE_LIST, "prediction")
        msg.scale.x = 0.027
        msg.color = ColorRGBA(r=0.09, g=0.69, b=0.94, a=0.48)
        xy = poses[:, :2]
        yaw = poses[:, 2]
        tips = xy + 0.17 * np.column_stack((np.cos(yaw), np.sin(yaw)))
        lines = np.stack((xy, tips), axis=1).reshape(-1, 2)
        msg.points = points(lines, 0.06)
        if len(likelihood):
            likelihood = np.asarray(likelihood, dtype=float).reshape(-1)

            # 5 bins by rank => each bin ~20% of points (robust even with many ties).
            n = likelihood.size
            bins = np.zeros(n, dtype=int)

            finite = np.isfinite(likelihood)
            if np.any(finite):
                order = np.argsort(likelihood[finite], kind="mergesort")
                ranks = np.empty(order.size, dtype=int)
                ranks[order] = np.arange(order.size)
                bins_finite = (ranks * 5) // order.size
                bins[finite] = np.minimum(bins_finite, 4)

            # Defensive in case LIKELIHOOD_COLORS isn't exactly length 5.
            color_idx = np.minimum(bins, len(LIKELIHOOD_COLORS) - 1)

            msg.color.a = 1.0
            msg.colors = [LIKELIHOOD_COLORS[i] for i in np.repeat(color_idx, 2)]
        self.prediction_pub.publish(msg)

    def publish_estimate(self, pose):
        msg = self.marker(Marker.ARROW, "estimated_pose")
        msg.header = pose.header
        msg.pose.position.x = pose.pose.position.x
        msg.pose.position.y = pose.pose.position.y
        # Lift only the display arrow above the beams and ground-truth arrow.
        msg.pose.position.z = 0.65
        msg.pose.orientation = pose.pose.orientation
        msg.scale.x, msg.scale.y, msg.scale.z = 0.90, 0.18, 0.18
        msg.color = ColorRGBA(r=0.0, g=0.78, b=0.59, a=1.0)
        self.estimate_pub.publish(msg)

    def publish_truth(self, pose):
        tip = pose[:2] + 0.5 * np.array((np.cos(pose[2]), np.sin(pose[2])))
        msg = self.marker(Marker.ARROW, "ground_truth")
        msg.points = points((pose[:2], tip), 0.30)
        msg.scale.x, msg.scale.y, msg.scale.z = 0.07, 0.17, 0.18
        msg.color = ColorRGBA(r=0.88, g=0.12, b=0.69, a=1.0)
        self.truth_pub.publish(msg)


class VisualizerNode(Node):
    def __init__(self, args):
        super().__init__("visualizer", namespace="lab3")
        self.scene = Scene(self, RETAINED)
        self.create_subscription(
            PlannedPath, "route", self.scene.publish_path, RETAINED
        )
        self.create_subscription(
            ParticleCloud, "particles", self.draw_particles, RETAINED
        )
        self.create_subscription(
            PoseStamped, "estimated_pose", self.scene.publish_estimate, RETAINED
        )
        pose = Subscriber(self, PoseStamped, "actual_pose", qos_profile=RETAINED)
        scan = Subscriber(self, LaserScan, "simulated_beams", qos_profile=RETAINED)
        self.synchronizer = TimeSynchronizer([pose, scan], 10)
        self.synchronizer.registerCallback(self.draw_robot)
        self.snapshot_cloud = None
        if args.inspect_topics:
            # Compass mode can stop at the initial student exercise.
            self.snapshot_stage = (0, "Uniform global prior") if args.compass else (1, "Weight update")
            self.snapshot_cloud = SimpleFilter()
            sensors = Subscriber(self, SensorFrame, "sensors", qos_profile=RETAINED)
            self.snapshot_sync = TimeSynchronizer([sensors, pose, self.snapshot_cloud], 10)
            self.snapshot_sync.registerCallback(
                lambda sensor, truth, cloud: print_topic_snapshot(args.seed, sensor, truth, cloud)
            )

    def draw_particles(self, msg):
        if self.snapshot_cloud is not None and (msg.step, msg.phase) == self.snapshot_stage:
            self.snapshot_cloud.signalMessage(msg)
            self.snapshot_cloud = None
        self.scene.publish_particles(
            np.asarray(msg.poses).reshape(-1, 3), msg.likelihoods
        )

    def draw_robot(self, msg, scan):
        p, q = msg.pose.position, msg.pose.orientation
        pose = np.array([p.x, p.y, 2 * np.arctan2(q.z, q.w)])
        self.scene.publish_truth(pose)
        self.scene.publish_beams(pose, scan, msg.header.stamp)


@contextmanager
def run_rviz(enabled):
    """Launch the configured viewer and stop it when the simulation exits."""
    if not enabled:
        yield None
        return
    config = Path(__file__).resolve().parent.parent / "localization.rviz"
    rviz = subprocess.Popen(["rviz2", "-d", str(config)])
    try:
        yield rviz
    finally:
        if rviz.poll() is None:
            rviz.terminate()
            try:
                rviz.wait(timeout=5)
            except subprocess.TimeoutExpired:
                rviz.kill()
                rviz.wait()
