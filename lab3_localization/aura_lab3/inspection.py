"""One synchronized example of the messages students can inspect with ROS 2."""
import numpy as np


def print_topic_snapshot(seed, sensor, truth, cloud):
    stamp = sensor.header.stamp
    print(f"\nROS 2 topic snapshot | seed {seed} | step {sensor.step} | "
          f"{cloud.phase} | stamp {stamp.sec}.{stamp.nanosec:09d}")
    print(f"/lab3/sensors: left = {sensor.left_delta_rad:+.6f} rad, "
          f"right = {sensor.right_delta_rad:+.6f} rad, "
          f"travel = {sensor.forward_m:+.6f} m, yaw change = {sensor.yaw_delta_rad:+.6f} rad")
    for i, beam in enumerate(sensor.beams):
        print(f"  Beam {i:02d}: bearing = {beam.bearing_rad:+.3f} rad, "
              f"range = {beam.range_m:.3f} m, hit = {beam.hit_wall}")
    if len(sensor.compass_yaw_rad):
        print(f"  Compass heading = {sensor.compass_yaw_rad[0]:+.6f} rad")
    p, q = truth.pose.position, truth.pose.orientation
    print(f"/lab3/actual_pose: x = {p.x:.3f} m, y = {p.y:.3f} m, "
          f"yaw = {2 * np.arctan2(q.z, q.w):+.3f} rad")
    weights = np.asarray(cloud.weights)
    i = int(np.argmax(weights))
    x, y, yaw = cloud.poses[3*i:3*i+3]
    print(f"/lab3/particles: {len(weights)} particles, effective count = "
          f"{1 / (weights @ weights):.1f}, max-weight particle[{i}] = "
          f"({x:.3f} m, {y:.3f} m, {yaw:+.3f} rad), weight = {weights[i]:.6g}\n",
          flush=True)
