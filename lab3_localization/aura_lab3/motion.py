"""Lab 2 differential-drive kinematics, vectorized for particle poses."""
import numpy as np

WHEEL_RADIUS = 0.05
TRACK_WIDTH = 0.30


def wheel_motion(left, right):
    """Return forward displacement in metres and change in yaw in radians."""
    return WHEEL_RADIUS * (left + right) / 2, WHEEL_RADIUS * (right - left) / TRACK_WIDTH


def wheel_turns(distance, turn):
    """Inverse kinematics: left and right wheel increments in radians."""
    return np.array([(distance - TRACK_WIDTH * turn / 2) / WHEEL_RADIUS,
                     (distance + TRACK_WIDTH * turn / 2) / WHEEL_RADIUS])


def wrap_angle(angle):
    return (angle + np.pi) % (2 * np.pi) - np.pi


def integrate(poses, distance, turn):
    """Lab 2 midpoint integration for one pose or an array of particle poses."""
    x, y, yaw = np.moveaxis(poses, -1, 0)
    mid = yaw + turn / 2
    return np.stack((x + distance * np.cos(mid), y + distance * np.sin(mid),
                     wrap_angle(yaw + turn)), axis=-1)
