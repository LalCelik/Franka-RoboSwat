"""Evaluate trajectory predictions against detected ball positions, by horizon."""
from collections import deque
from dataclasses import dataclass

import numpy as np
import rclpy
from geometry_msgs.msg import PointStamped
from nav_msgs.msg import Path
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray
from std_msgs.msg import MultiArrayDimension


@dataclass
class CachedPrediction:
    """A predicted path and the image time of the measurement that produced it."""
    t_ref: float
    times: np.ndarray
    positions: np.ndarray


class PredictionEvaluator(Node):
    """
    Compute cumulative EKF and WLS position-error statistics versus horizon.

    Every true measurement is compared against every cached prediction whose
    time span covers it. Each comparison has a lead time (truth time minus the
    prediction's reference time) and is filed into a horizon bin. EKF and WLS
    are only scored on a bin when both have a prediction for it, so both
    methods are always evaluated on identical samples.

    Written by Claude, reviewed by Jared

    Published topics (Float64MultiArray, row-major):
      /ball_trajectory/evaluation/ekf and /wls
          shape (horizon, metric, statistic) = (n_bins, 4, 3)
          metric:    0 Euclidean, 1 |X|, 2 |Y|, 3 |Z|
          statistic: 0 mean, 1 median, 2 population std
          Bins with no samples yet are NaN.
      /ball_trajectory/evaluation/horizons
          shape (n_bins, 2) = [horizon_sec, sample_count]
    """

    _METHODS = ('ekf', 'wls')

    def __init__(self):
        """Initialize subscriptions, statistics, and result publishers."""
        super().__init__('prediction_evaluator')

        self.declare_parameter('true_position_topic', '/projectile/points')
        self.declare_parameter('wls_path_topic', '/ball_trajectory/wls_path')
        self.declare_parameter('ekf_path_topic', '/ball_trajectory/ekf_path')
        self.declare_parameter('session_timeout_sec', 0.5)
        # Bin width should match the camera frame period (30 fps -> 1/30 s).
        self.declare_parameter('horizon_bin_sec', 1.0 / 30.0)
        self.declare_parameter('max_horizon_sec', 0.2)
        # Predictions made from the same frame as the truth are excluded.
        self.declare_parameter('min_lead_sec', 1e-3)

        true_topic = self.get_parameter('true_position_topic').value
        ekf_topic = self.get_parameter('ekf_path_topic').value
        wls_topic = self.get_parameter('wls_path_topic').value
        self._session_timeout = float(
            self.get_parameter('session_timeout_sec').value
        )
        self._bin_sec = float(self.get_parameter('horizon_bin_sec').value)
        max_horizon = float(self.get_parameter('max_horizon_sec').value)
        self._min_lead = float(self.get_parameter('min_lead_sec').value)
        self._n_bins = max(1, int(round(max_horizon / self._bin_sec)))

        self._predictions = {m: deque(maxlen=30) for m in self._METHODS}

        self.create_subscription(PointStamped, true_topic, self._truth_callback, 10)
        self.create_subscription(Path, ekf_topic, self._ekf_path_callback, 10)
        self.create_subscription(Path, wls_topic, self._wls_path_callback, 10)

        self._result_pubs = {
            'ekf': self.create_publisher(
                Float64MultiArray, '/ball_trajectory/evaluation/ekf', 10
            ),
            'wls': self.create_publisher(
                Float64MultiArray, '/ball_trajectory/evaluation/wls', 10
            ),
        }
        self._horizon_pub = self.create_publisher(
            Float64MultiArray, '/ball_trajectory/evaluation/horizons', 10
        )

        # _errors[method][bin_index] -> list of [euclidean, |x|, |y|, |z|]
        self._errors = self._empty_errors()
        self._last_truth_sec: float | None = None

    # ------------------------------------------------------------------ paths

    def _ekf_path_callback(self, msg: Path) -> None:
        """Cache the latest EKF path."""
        self._cache_path('ekf', msg)

    def _wls_path_callback(self, msg: Path) -> None:
        """Cache the latest WLS path."""
        self._cache_path('wls', msg)

    def _cache_path(self, method: str, msg: Path) -> None:
        """Convert a timestamped Path into compact arrays for later interpolation."""
        if not msg.poses:
            return

        times = np.asarray(
            [
                pose.header.stamp.sec + pose.header.stamp.nanosec * 1e-9
                for pose in msg.poses
            ],
            dtype=float,
        )
        positions = np.asarray(
            [
                [
                    pose.pose.position.x,
                    pose.pose.position.y,
                    pose.pose.position.z,
                ]
                for pose in msg.poses
            ],
            dtype=float,
        )
        if (
            len(times) != len(positions)
            or not np.all(np.isfinite(times))
            or not np.all(np.isfinite(positions))
            or np.any(np.diff(times) <= 0.0)
        ):
            self.get_logger().warning(f'Ignoring invalid {method} trajectory path')
            return

        t_ref = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self._predictions[method].append(CachedPrediction(t_ref, times, positions))

    # ------------------------------------------------------------------ truth

    def _truth_callback(self, msg: PointStamped) -> None:
        """Score every earlier prediction that covers this measurement's time."""
        t_truth = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        truth = np.array([msg.point.x, msg.point.y, msg.point.z], dtype=float)
        if not np.all(np.isfinite(truth)):
            return

        

        # If been more than session timeout, a new throw has begun
        if (self._last_truth_sec is not None
                and t_truth - self._last_truth_sec > self._session_timeout):
            self._end_session()
        self._last_truth_sec = t_truth

        by_bin = {m: self._estimates_by_bin(m, t_truth) for m in self._METHODS}
        common_bins = set(by_bin['ekf']) & set(by_bin['wls'])
        if not common_bins:
            return

        # Calculate the error for each method for each prediction that included current truth time
        for b in common_bins:
            for method in self._METHODS:
                diff = by_bin[method][b] - truth
                self._errors[method][b - 1].append(
                    np.concatenate(([np.linalg.norm(diff)], np.abs(diff)))
                )

        for method in self._METHODS:
            self._publish_statistics(method)
        self._publish_horizons()

        self.get_logger().info(
            self._format_summary(),
            throttle_duration_sec=1.0,
        )

    def _estimates_by_bin(self, method: str, t_truth: float) -> dict[int, np.ndarray]:
        """
        Interpolate each usable cached path at t_truth, keyed by horizon bin.

        Bin b (1-based) covers lead times near b * horizon_bin_sec. If several
        paths land in one bin (timing jitter), the one closest to the bin
        center is used. Paths whose time span does not contain t_truth are
        skipped, and no extrapolation is done.
        """
        best: dict[int, tuple[float, CachedPrediction]] = {}
        for pred in self._predictions[method]:
            lead = t_truth - pred.t_ref
            if lead < self._min_lead:
                continue
            b = int(round(lead / self._bin_sec))
            if b < 1 or b > self._n_bins:
                continue
            if not (pred.times[0] <= t_truth <= pred.times[-1]):
                continue
            dist = abs(lead - b * self._bin_sec)
            if b not in best or dist < best[b][0]:
                best[b] = (dist, pred)

        return {
            b: np.array(
                [np.interp(t_truth, pred.times, pred.positions[:, i]) for i in range(3)]
            )
            for b, (_, pred) in best.items()
        }

    # ------------------------------------------------------------- statistics

    def _empty_errors(self) -> dict[str, list[list[np.ndarray]]]:
        """Return empty per-method, per-bin error lists."""
        return {m: [[] for _ in range(self._n_bins)] for m in self._METHODS}

    def _compute_statistics(self, method: str) -> np.ndarray:
        """Return (n_bins, 4, 3) array of mean, median, std; NaN for empty bins."""
        stats = np.full((self._n_bins, 4, 3), np.nan)
        for i, samples in enumerate(self._errors[method]):
            if not samples:
                continue
            arr = np.asarray(samples, dtype=float)
            stats[i] = np.column_stack(
                (np.mean(arr, axis=0), np.median(arr, axis=0), np.std(arr, axis=0))
            )
        return stats

    def _publish_statistics(self, method: str) -> None:
        """Publish the (horizon, metric, statistic) statistics array."""
        stats = self._compute_statistics(method)
        n = self._n_bins

        message = Float64MultiArray()
        message.layout.dim = [
            MultiArrayDimension(label='horizon', size=n, stride=n * 12),
            MultiArrayDimension(label='error_metric', size=4, stride=12),
            MultiArrayDimension(label='statistic', size=3, stride=3),
        ]
        message.layout.data_offset = 0
        message.data = stats.reshape(-1).tolist()
        self._result_pubs[method].publish(message)

    def _publish_horizons(self) -> None:
        """Publish [horizon_sec, sample_count] for each bin."""
        n = self._n_bins
        rows = [
            [(i + 1) * self._bin_sec, float(len(self._errors['ekf'][i]))]
            for i in range(n)
        ]
        message = Float64MultiArray()
        message.layout.dim = [
            MultiArrayDimension(label='horizon', size=n, stride=n * 2),
            MultiArrayDimension(label='field', size=2, stride=2),
        ]
        message.layout.data_offset = 0
        message.data = [v for row in rows for v in row]
        self._horizon_pub.publish(message)

    def _format_summary(self) -> str:
        """Format Euclidean mean error per horizon bin for both methods."""
        stats = {m: self._compute_statistics(m) for m in self._METHODS}
        lines = ['Euclidean mean error by horizon (m):']
        for i in range(self._n_bins):
            count = len(self._errors['ekf'][i])
            if count == 0:
                continue
            lines.append(
                f'  +{(i + 1) * self._bin_sec * 1000:3.0f} ms  n={count:3d}  '
                f'EKF={stats["ekf"][i, 0, 0]:.4f}  '
                f'WLS={stats["wls"][i, 0, 0]:.4f}'
            )
        return '\n'.join(lines)

    def _end_session(self) -> None:
        """Log the finished throw's summary and start fresh statistics."""
        if any(self._errors['ekf'][i] for i in range(self._n_bins)):
            self.get_logger().info('Throw finished.\n' + self._format_summary())
        self._errors = self._empty_errors()
        # Cached paths are not cleared: each spans only ~0.2 s, shorter than the
        # session timeout, so old paths can no longer cover a new throw's times.

def main(args=None):
    """Run the prediction evaluator node."""
    rclpy.init(args=args)
    node = PredictionEvaluator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()