"""Global Monte Carlo localization using a beam range model."""

import numpy as np

from .motion import integrate, wheel_motion
from .world import BEARINGS, MAX_RANGE, RESOLUTION, wrap_angle

DEFAULT_PARTICLES = 30000
RESAMPLE_THRESHOLD = 0.55


class ParticleFilter:
    """Estimate a robot pose with a set of weighted Monte Carlo particles."""

    def __init__(
        self,
        known_map,
        rng: np.random.Generator,
        count=DEFAULT_PARTICLES,
        resample_threshold=RESAMPLE_THRESHOLD,
    ):
        self.map = known_map
        self.rng = rng
        self.count = count
        self.poses = self._sample_global(count)
        self.weights = np.full(count, 1.0 / count)
        self.resample_threshold = resample_threshold

    def _sample_global(self, count):
        cells = self.map.free_cells[
            self.rng.integers(len(self.map.free_cells), size=count)
        ]
        xy = (cells + self.rng.random((count, 2))) * RESOLUTION
        return np.column_stack((xy, self.rng.uniform(-np.pi, np.pi, count)))

    def predict(self, left_delta_rad, right_delta_rad):
        """Propagate each particle with differential-drive encoder odometry."""
        distance, turn = wheel_motion(left_delta_rad, right_delta_rad)
        # Per-particle uncertainty in forward travel (m) and yaw change (rad).
        noise = self.rng.normal(0.0, (0.025, 0.033), (self.count, 2))
        self.poses = integrate(self.poses, distance + noise[:, 0], turn + noise[:, 1])
        if not np.any(self.map.is_free(self.poses[:, :2]) & (self.weights > 0)):
            self.poses = self._sample_global(self.count)
            self.weights.fill(1.0 / self.count)

    def update(self, ranges):
        """Apply the sensor model: Weight particles by the likelihood of matching the observed beam ranges."""
        # Set invalid particles to zero weight immediately to avoid computing their likelihood.
        valid = self.map.is_free(self.poses[:, :2])
        self.weights[~valid] = 0.0
        active = self.weights > 0

        # Score all beams using a Gaussian likelihood model. Temper the joint
        # likelihood because adjacent beams share much of their information.
        expected = np.clip(self.map.scan(self.poses[active], BEARINGS), 0.0, MAX_RANGE)
        error = (expected - ranges) / 0.25
        beam_score = np.exp(-0.5 * error**2)
        log_likelihood = 0.08 * np.log(beam_score).sum(axis=1)
        relative_likelihood = np.zeros(self.count)
        relative_likelihood[active] = np.exp(log_likelihood)
        self.weights *= relative_likelihood
        self.weights /= self.weights.sum()
        return relative_likelihood

    def update_fusion(self, ranges, compass_yaw_rad):
        """Exercise: update normalized particle weights using lidar and compass.

        Return one relative likelihood per particle, as in update(). The compass
        measures map-frame yaw in radians, with 0.1 rad Gaussian noise.
        """
        raise NotImplementedError(
            "Implement ParticleFilter.update_fusion for --compass"
        )

    def estimate(self, method="weighted-mean"):
        """Return one map-frame (x, y, yaw) pose from the weighted particles."""
        if method == "mode":
            # Discrete mode: the first maximum-weight particle wins a tie.
            return self.poses[np.argmax(self.weights)].copy()
        if method == "user":
            return self.estimate_user()
        if method != "weighted-mean":
            raise ValueError(f"Unknown estimate method: {method}")

        x, y = np.average(self.poses[:, :2], axis=0, weights=self.weights)
        yaw = self.poses[:, 2]
        sine = np.average(np.sin(yaw), weights=self.weights)
        cosine = np.average(np.cos(yaw), weights=self.weights)
        if np.hypot(sine, cosine) < 1e-12:
            # The circular mean is undefined for cancelling headings.
            heading = yaw[np.argmax(self.weights)]
        else:
            heading = np.arctan2(sine, cosine)
        return np.array([x, y, heading])

    def estimate_user(self):
        """Exercise: return (x in m, y in m, yaw in rad) from self.poses and self.weights."""
        # TODO: implement your estimator. None skips publishing the estimate.
        return None

    def _effective_count(self):
        return 1.0 / np.square(self.weights).sum()

    def _should_resample(self):
        return self._effective_count() < self.resample_threshold * self.count

    def resample(self) -> bool:
        """Return True when the effective count triggers resampling."""
        if not self._should_resample():
            return False
        indices = self.rng.choice(
            self.count,
            size=self.count,
            replace=True,
            p=self.weights,
        )
        self.poses = self.poses[indices].copy()
        self.weights.fill(1.0 / self.count)
        return True
