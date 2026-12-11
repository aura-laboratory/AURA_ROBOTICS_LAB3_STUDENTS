"""Known occupancy map and the scripted robot simulation."""

from dataclasses import dataclass

import numpy as np

from .motion import integrate, wheel_motion, wheel_turns, wrap_angle

RESOLUTION = 0.1
MAX_RANGE = 3.5
BEARINGS = np.linspace(-np.pi, np.pi, 36, endpoint=False)
RANGE_NOISE = 0.25

# These poses are available to the simulator and the optional truth display.
# The particle filter receives only the map, relative odometry and ranges.
START = (3.4, 3.0, 0.0)
ROUTE = ((12.4, 3.0), (15.4, 2.2), (18.6, 2.2), (18.6, 6.0))


def wall_segments(grid):
    """Merge collinear occupancy transitions into ray-casting segments."""
    segments = []
    for row, line in enumerate(grid):
        ends = np.flatnonzero(np.diff(np.r_[False, line, False]))
        segments.extend((row, start, end) for start, end in zip(ends[::2], ends[1::2]))
    return np.asarray(segments) * RESOLUTION


class KnownMap:
    def __init__(self):
        self.occupied = np.ones((180, 210), dtype=bool)

        def rectangle(x0, y0, x1, y1, occupied=False):
            x0, y0, x1, y1 = (round(v / RESOLUTION) for v in (x0, y0, x1, y1))
            self.occupied[y0:y1, x0:x1] = occupied

        for offset in (0, 6, 12):
            rectangle(0.5, 1.5 + offset, 18.4, 4.5 + offset)
            rectangle(1.2, 3.8 + offset, 2.0, 4.5 + offset, occupied=True)
            rectangle(4.7, 1.5 + offset, 5.8, 2.1 + offset, occupied=True)
            rectangle(6.1, 4.5 + offset, 7.2, 5.2 + offset)

        rectangle(17.8, 0.5, 20.5, 17.5)
        rectangle(9.5, 0.5, 12.9, 1.5)
        rectangle(13.8, 3.3, 15.3, 4.5, occupied=True)
        rectangle(10.2, 10.5, 14.5, 11.5)
        rectangle(12.8, 7.5, 14.8, 8.4, occupied=True)
        rectangle(9.9, 13.5, 11.9, 14.6, occupied=True)
        rectangle(15.0, 16.5, 17.1, 17.5)
        rectangle(19.3, 6.4, 20.5, 7.6, occupied=True)

        self._index_grid()

    @classmethod
    def from_grid(cls, occupied):
        """Index the known occupancy grid received from the simulator."""
        world = cls.__new__(cls)
        world.occupied = occupied
        world._index_grid()
        return world

    def _index_grid(self):
        self.free_cells = np.argwhere(~self.occupied)[:, ::-1]
        self.horizontal = wall_segments(self.occupied[1:] != self.occupied[:-1])
        self.horizontal[:, 0] += RESOLUTION
        self.vertical = wall_segments(self.occupied[:, 1:].T != self.occupied[:, :-1].T)
        self.vertical[:, 0] += RESOLUTION

    def is_free(self, xy):
        x, y = np.floor(xy / RESOLUTION).astype(int).T
        height, width = self.occupied.shape
        in_bounds = (0 <= x) & (x < width) & (0 <= y) & (y < height)
        return in_bounds & ~self.occupied[y.clip(0, height - 1), x.clip(0, width - 1)]

    def scan(self, poses, bearings=BEARINGS, *, limit=MAX_RANGE):
        """Ray cast against the same cell boundaries published to RViz."""
        ranges = np.empty((len(poses), len(bearings)))
        for start in range(0, len(poses), 512):
            batch = poses[start : start + 512]
            x, y, yaw = batch[:, None, :].transpose(2, 0, 1)
            dx, dy = np.cos(yaw + bearings), np.sin(yaw + bearings)
            closest = np.full(dx.shape, limit)
            for segments, normal, tangent, direction, along in (
                (self.vertical, x, y, dx, dy),
                (self.horizontal, y, x, dy, dx),
            ):
                # A ray parallel to a wall cannot intersect it.
                divisor = np.where(np.abs(direction) > 1e-10, direction, np.nan)
                for coordinate, lower, upper in segments:
                    distance = (coordinate - normal) / divisor
                    hit = tangent + distance * along
                    valid = (distance >= 0) & (hit >= lower) & (hit <= upper)
                    np.minimum(closest, np.where(valid, distance, limit), out=closest)
            ranges[start : start + len(batch)] = closest
        return ranges


@dataclass(frozen=True)
class Observation:
    wheel_deltas: np.ndarray
    ranges: np.ndarray
    beam_lengths: np.ndarray
    hits: np.ndarray


def route_poses():
    """Sample a cubic Hermite spline at near-constant arc-length spacing."""
    waypoints = np.array((START[:2], *ROUTE))
    knots = [waypoints[0]]
    for start, end in zip(waypoints, waypoints[1:]):
        # Intermediate knots keep the long corridor runs straight and limit
        # corner rounding to the immediate neighborhood of each waypoint.
        count = max(1, int(np.ceil(np.linalg.norm(end - start) / 1.2)))
        knots.extend(np.linspace(start, end, count + 1)[1:])
    knots = np.asarray(knots)
    chords = np.diff(knots, axis=0)
    lengths = np.linalg.norm(chords, axis=1)
    directions = chords / lengths[:, None]
    tangents = np.vstack(
        (directions[0], (directions[:-1] + directions[1:]), directions[-1])
    )
    tangents /= np.linalg.norm(tangents, axis=1, keepdims=True)

    spacing = 0.2
    dense_xy = []
    dense_dxy = []
    for i, (chord, length) in enumerate(zip(chords, lengths)):
        # Tangents are derivatives with respect to chord length. Convert to
        # the local segment parameter t in [0, 1] for the cubic coefficients.
        m0, m1 = length * tangents[i : i + 2]
        a = m0 + m1 - 2 * chord
        b = 3 * chord - 2 * m0 - m1
        dense_steps = max(8, int(np.ceil(length / 0.02)))
        t_values = np.linspace(0.0, 1.0, dense_steps + 1)
        if i:
            t_values = t_values[1:]
        t_column = t_values[:, None]
        points = knots[i] + t_column * (m0 + t_column * (b + t_column * a))
        derivatives = m0 + t_column * (2 * b + 3 * t_column * a)
        dense_xy.append(points)
        dense_dxy.append(derivatives)

    dense_xy = np.vstack(dense_xy)
    dense_dxy = np.vstack(dense_dxy)
    cumulative = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(dense_xy, axis=0), axis=1))]
    total_length = cumulative[-1]
    step_count = max(1, int(np.round(total_length / spacing)))
    target_distances = np.linspace(0.0, total_length, step_count + 1)

    x = np.interp(target_distances, cumulative, dense_xy[:, 0])
    y = np.interp(target_distances, cumulative, dense_xy[:, 1])
    dx = np.interp(target_distances, cumulative, dense_dxy[:, 0])
    dy = np.interp(target_distances, cumulative, dense_dxy[:, 1])
    yaws = np.arctan2(dy, dx)

    samples = np.column_stack((x, y, yaws))
    samples[0] = START
    return samples


def route_commands():
    poses = route_poses()
    for (x, y, yaw), (next_x, next_y, next_yaw) in zip(poses, poses[1:]):
        dx, dy = next_x - x, next_y - y
        distance = np.hypot(dx, dy)
        yield wheel_turns(distance, wrap_angle(next_yaw - yaw))


class Simulator:
    def __init__(self, known_map, rng:np.random.Generator):
        self.map = known_map
        self.rng = rng
        self.pose = np.array(START)

    def observe(self, command=None):
        if command is None:
            encoders = np.zeros(2)
        else:
            self.pose = integrate(self.pose, *wheel_motion(*command))
            # Lab 2 encoder scale biases and independent wheel noise (rad).
            encoders = command + self.rng.normal(0, 0.004, 2)
        wall_distances = self.map.scan(self.pose[None, :], limit=np.inf)[0]
        hits = wall_distances <= MAX_RANGE
        beam_lengths = np.minimum(wall_distances, MAX_RANGE)
        ranges = np.clip(
            beam_lengths + self.rng.normal(0.0, RANGE_NOISE, beam_lengths.shape),
            0,
            MAX_RANGE,
        )
        return Observation(encoders, ranges, beam_lengths, hits)
