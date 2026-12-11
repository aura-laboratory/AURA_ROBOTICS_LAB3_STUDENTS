"""Own the world and publish synchronized simulator outputs."""
import numpy as np
from aura_lab3_msgs.msg import BeamObservation, SensorFrame
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid, Path
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from std_msgs.msg import UInt32

from .motion import wheel_motion
from .transport import RETAINED, stamped_pose
from .world import (BEARINGS, MAX_RANGE, RESOLUTION, KnownMap, Simulator,
                    route_commands, route_poses, wrap_angle)


class SimulatorNode(Node):
    def __init__(self, sensor_seed, compass_seed, compass):
        super().__init__("simulator", namespace="lab3")
        world = KnownMap()
        self.robot = Simulator(world, np.random.default_rng(sensor_seed))
        self.compass_rng = np.random.default_rng(compass_seed) if compass else None
        self.commands = iter(route_commands())
        self.next_command = next(self.commands, None)
        self.step = 0
        self.sensors = self.create_publisher(SensorFrame, "sensors", RETAINED)
        self.pose_pub = self.create_publisher(PoseStamped, "actual_pose", RETAINED)
        self.scan_pub = self.create_publisher(LaserScan, "simulated_beams", RETAINED)
        self.map_pub = self.create_publisher(OccupancyGrid, "map", RETAINED)
        self.path_pub = self.create_publisher(Path, "route", RETAINED)
        self.create_subscription(UInt32, "request_step", self.advance, RETAINED)

        stamp = self.get_clock().now().to_msg()
        grid = OccupancyGrid()
        grid.header.frame_id = "map"
        grid.header.stamp = stamp
        grid.info.resolution = RESOLUTION
        grid.info.height, grid.info.width = world.occupied.shape
        grid.info.origin.orientation.w = 1.0
        grid.data = (world.occupied.ravel() * 100).tolist()
        self.map_pub.publish(grid)
        route = Path()
        route.header = grid.header
        route.poses = [stamped_pose(*pose, stamp) for pose in route_poses()]
        self.path_pub.publish(route)
        self.observe()

    def advance(self, request):
        if request.data != self.step + 1 or self.next_command is None:
            return
        self.step += 1
        command = self.next_command
        self.next_command = next(self.commands, None)
        self.observe(command)

    def observe(self, command=None):
        scan = self.robot.observe(command)
        stamp = self.get_clock().now().to_msg()
        self.pose_pub.publish(stamped_pose(*self.robot.pose, stamp))
        frame = SensorFrame()
        frame.header.frame_id = "base_link"
        frame.header.stamp = stamp
        frame.step = self.step
        frame.last_step = self.next_command is None
        frame.left_delta_rad, frame.right_delta_rad = scan.wheel_deltas.tolist()
        frame.forward_m, frame.yaw_delta_rad = wheel_motion(frame.left_delta_rad, frame.right_delta_rad)
        frame.left_m = 0.0
        frame.max_range_m = MAX_RANGE
        frame.beams = [
            BeamObservation(bearing_rad=float(angle), range_m=float(distance), hit_wall=bool(hit))
            for angle, distance, hit in zip(BEARINGS, scan.ranges, scan.hits)
        ]
        if self.compass_rng is not None:
            heading = self.robot.pose[2] + self.compass_rng.normal(0, 0.1)
            frame.compass_yaw_rad = [float(wrap_angle(heading))]
        self.sensors.publish(frame)

        # Ideal simulated rays for display; infinity denotes a missing return.
        rays = LaserScan()
        rays.header = frame.header
        rays.angle_min, rays.angle_max = float(BEARINGS[0]), float(BEARINGS[-1])
        rays.angle_increment = float(BEARINGS[1] - BEARINGS[0])
        rays.range_max = MAX_RANGE
        rays.ranges = np.where(scan.hits, scan.beam_lengths, np.inf).tolist()
        self.scan_pub.publish(rays)
