"""Run the localization scenario and publish filter stages to RViz."""

import argparse
from math import isfinite

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor

from .localizer_node import LocalizerNode
from .particle_filter import DEFAULT_PARTICLES
from .rviz import VisualizerNode, run_rviz
from .simulator_node import SimulatorNode


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--particles", type=int, default=DEFAULT_PARTICLES)
    parser.add_argument(
        "--seed",
        type=int,
        default=11,
        help="seed for the reproducible sensor and particle streams",
    )
    parser.add_argument(
        "--step-seconds", type=float,
        help="seconds to display each completed filter operation (default: 1 with RViz, 0 with --no-rviz)",
    )
    parser.add_argument(
        "--no-rviz", action="store_true", help="publish topics without opening RViz"
    )
    parser.add_argument(
        "--estimate", choices=("mode", "weighted-mean", "user"), default="mode",
        help="pose estimate: highest-weight particle (default), weighted mean, or student method",
    )
    parser.add_argument(
        "--resample-threshold", type=float, default=0.55,
        help="resampling threshold for the particle filter: a float value indicating the effective sample size fraction at which resampling occurs (default: 0.55)",
    )
    parser.add_argument("--compass", action="store_true",
                        help="enable compass measurements and the student fusion exercise")
    parser.add_argument("--inspect-topics", action="store_true",
                        help="print one synchronized wheel, lidar, pose and particle snapshot")
    args = parser.parse_args()
    if args.step_seconds is None:
        args.step_seconds = 0.0 if args.no_rviz else 1.0
    if (
        args.particles < 1
        or args.seed < 0
        or not isfinite(args.step_seconds)
        or args.step_seconds < 0
        or (args.step_seconds == 0 and not args.no_rviz)
    ):
        parser.error(
            "use a positive particle count, a nonnegative seed, and a finite positive phase duration (zero is allowed with --no-rviz)"
        )

    rclpy.init()
    executor = SingleThreadedExecutor()
    nodes = []
    try:
        sensor_seed, filter_seed, compass_seed = np.random.SeedSequence(args.seed).spawn(3)
        nodes.append(SimulatorNode(sensor_seed, compass_seed, args.compass))
        nodes.append(LocalizerNode(args, filter_seed))
        nodes.append(VisualizerNode(args))
        for node in nodes:
            executor.add_node(node)
        with run_rviz(enabled=not args.no_rviz) as rviz:
            while rclpy.ok() and (rviz is None or rviz.poll() is None):
                executor.spin_once(timeout_sec=0.2)
            return 0 if rviz is None else (rviz.poll() or 0)
    except (KeyboardInterrupt, ExternalShutdownException):
        return 0
    finally:
        executor.shutdown()
        for node in reversed(nodes):
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
