"""Run global localization from the known map and sensor messages."""

from array import array

import numpy as np
from aura_lab3_msgs.msg import ParticleCloud, PlaybackState, SensorFrame
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from std_msgs.msg import String, UInt32

from .particle_filter import ParticleFilter
from .transport import RETAINED, stamped_pose
from .world import KnownMap


class LocalizerNode(Node):
    def __init__(self, args, seed):
        super().__init__("localizer", namespace="lab3")
        self.args = args
        self.rng = np.random.default_rng(seed)
        self.filter = None
        self.frame = None
        self.phase = "Waiting for sensors"
        self.step = 0
        self.paused = False
        self.finished = False
        self.awaiting_frame = False
        self.cloud = self.create_publisher(ParticleCloud, "particles", RETAINED)
        self.estimate_pub = self.create_publisher(
            PoseStamped, "estimated_pose", RETAINED
        )
        self.request = self.create_publisher(UInt32, "request_step", RETAINED)
        self.state = self.create_publisher(PlaybackState, "playback_state", RETAINED)
        self.create_subscription(OccupancyGrid, "map", self.receive_map, RETAINED)
        self.create_subscription(SensorFrame, "sensors", self.receive_frame, RETAINED)
        self.create_subscription(String, "playback_command", self.control, 10)
        self.timer = self.create_timer(args.step_seconds, self.tick)
        self.timer.cancel()

    def receive_map(self, msg):
        if self.filter is None:
            occupied = (
                np.asarray(msg.data).reshape(msg.info.height, msg.info.width) != 0
            )
            self.filter = ParticleFilter(
                KnownMap.from_grid(occupied),
                self.rng,
                self.args.particles,
                self.args.resample_threshold,
            )
            self.start_if_ready()

    def receive_frame(self, msg):
        if self.frame is None:
            self.frame = msg
            self.step = msg.step
            self.start_if_ready()
        elif self.awaiting_frame and msg.step == self.step + 1:
            self.frame = msg
            self.step = msg.step
            self.awaiting_frame = False
            self.filter.predict(msg.left_delta_rad, msg.right_delta_rad)
            self.complete("Prediction")

    def start_if_ready(self):
        if self.filter is not None and self.frame is not None:
            self.complete("Uniform global prior")

    def publish_state(self):
        self.state.publish(
            PlaybackState(
                step=self.step,
                phase=self.phase,
                paused=self.paused,
                finished=self.finished,
            )
        )

    def complete(self, phase, likelihood=None):
        self.phase = phase
        msg = ParticleCloud()
        msg.header.frame_id = "map"
        msg.header.stamp = self.frame.header.stamp
        msg.phase, msg.step = phase, self.step
        msg.poses = array("d", self.filter.poses.ravel())
        msg.weights = array("d", self.filter.weights)
        if likelihood is not None:
            msg.likelihoods = array("d", likelihood)
        self.cloud.publish(msg)
        estimate = self.filter.estimate(self.args.estimate)
        if estimate is not None:
            self.estimate_pub.publish(stamped_pose(*estimate, self.frame.header.stamp))
        self.publish_state()
        self.get_logger().info(f"Step {self.step} | {phase}")
        if not self.paused:
            self.timer.reset()

    def finish(self, phase):
        self.finished = True
        self.phase = phase
        self.timer.cancel()
        self.publish_state()
        self.get_logger().info(phase)

    def control(self, msg):
        if self.finished:
            return
        if msg.data == "pause":
            self.paused = True
            self.timer.cancel()
        elif msg.data == "resume":
            self.paused = False
            if (
                self.frame is not None
                and self.filter is not None
                and not self.awaiting_frame
            ):
                self.timer.reset()
        elif (
            msg.data == "next"
            and self.paused
            and self.frame is not None
            and self.filter is not None
        ):
            if not self.awaiting_frame:
                self.advance_phase()
            return
        self.publish_state()

    def tick(self):
        if self.paused or self.finished or self.awaiting_frame:
            return
        if self.phase == "Uniform global prior" and not self.args.no_rviz:
            if self.count_subscribers("/lab3/prediction") == 0:
                return
        self.advance_phase()

    def advance_phase(self):
        if self.phase in ("Uniform global prior", "Prediction"):
            ranges = np.array([beam.range_m for beam in self.frame.beams])
            if self.args.compass:
                if len(self.frame.compass_yaw_rad) != 1:
                    self.finish("Compass measurement missing")
                    return
                try:
                    scores = self.filter.update_fusion(
                        ranges, self.frame.compass_yaw_rad[0]
                    )
                except NotImplementedError as error:
                    self.finish(str(error))
                    return
            else:
                scores = self.filter.update(ranges)
            self.complete("Weight update", scores)
        elif self.phase == "Weight update" and self.filter.resample():
            self.complete("Resampling")
        elif self.frame.last_step:
            self.finish("Route complete")
        else:
            self.timer.cancel()
            self.awaiting_frame = True
            self.request.publish(UInt32(data=self.step + 1))
