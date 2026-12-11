"""
Sliding-Window Weighted Least Squares (WLS) Trajectory Estimator.

Fits a quadratic polynomial to recent 3D position measurements
using a sliding window to estimate current position and velocity,
and predict future ball trajectory.
"""

from collections import deque
from dataclasses import dataclass

import numpy as np


@dataclass
class TrajectoryPrediction:
    """Rolled-out ball state and future trajectory."""

    t_ref: float
    position: np.ndarray  # (3,) current estimated position [m]
    velocity: np.ndarray  # (3,) current estimated velocity [m/s]
    times: np.ndarray  # (M,) prediction timestamps [s]
    positions: np.ndarray  # (M, 3) predicted positions [m]
    velocities: np.ndarray  # (M, 3) predicted velocities [m/s]


class WLSTrajectoryEstimator:
    """Sliding-window Weighted Least Squares quadratic curve p(t) = c0 + c1*t + c2*t^2."""

    def __init__(
        self,
        window_size=8,
        min_frames=4,
        recency_tau_s=0.10,
        reset_timeout=0.25,
        ridge=1e-8,
    ):
        """Initialize sliding-window WLS parameters."""
        self.window_size = int(window_size)
        self.min_frames = int(min_frames)
        self.recency_tau_s = float(recency_tau_s)
        self.reset_timeout = float(reset_timeout)
        self.ridge = float(ridge)
        self.buffer = deque(maxlen=self.window_size)
        self.coeffs = None  # (3, 3): rows are [c0, c1, c2], cols are [x, y, z]
        self.last_t = None

    def reset(self):
        """Clear sliding window for a new throw."""
        self.buffer.clear()
        self.coeffs = None
        self.last_t = None

    def update(self, pos, t):
        """Append detection and fit quadratic trajectory using np.polyfit."""

        z = np.asarray(pos, dtype=float)
        t = float(t)

        # Check timestamp continuity
        if self.last_t is not None:
            dt = t - self.last_t

            if dt <= 0.0 or dt > self.reset_timeout:
                self.reset()

        # Store detection
        self.buffer.append((t, z))
        self.last_t = t

        if len(self.buffer) < self.min_frames:
            self.coeffs = None
            return

        # Extract buffered measurements
        times = np.array(
            [item[0] for item in self.buffer],
            dtype=float
        )

        pts = np.array(
            [item[1] for item in self.buffer],
            dtype=float
        )

        # Separate coordinates
        X = pts[:, 0]
        Y = pts[:, 1]
        Z = pts[:, 2]

        # Shift time relative to latest detection
        tau = times - self.last_t

        # Fit quadratic polynomial for each dimension
        coeff_x = np.polyfit(tau, X, 2)
        coeff_y = np.polyfit(tau, Y, 2)
        coeff_z = np.polyfit(tau, Z, 2)

        # Store coefficients
        self.coeffs = np.array([
            coeff_x,
            coeff_y,
            coeff_z
        ])

    def predict(self, horizon_s=0.20, dt_step=0.004):
        """Evaluate fitted quadratic trajectory."""

        if self.coeffs is None or self.last_t is None:
            return None

        # Generate future timestamps relative to latest detection
        n_steps = max(1, int(np.ceil(horizon_s / dt_step)))

        tau = np.linspace(0.0, horizon_s, n_steps + 1)

        # Extract coefficients
        coeff_x = self.coeffs[0]
        coeff_y = self.coeffs[1]
        coeff_z = self.coeffs[2]

        # Predict positions
        X_pred = np.polyval(coeff_x, tau)
        Y_pred = np.polyval(coeff_y, tau)
        Z_pred = np.polyval(coeff_z, tau)

        positions = np.column_stack((
            X_pred,
            Y_pred,
            Z_pred
        ))

        # Calculate velocities (derivative of position)
        velocities = np.column_stack((
            np.polyval(np.polyder(coeff_x), tau),
            np.polyval(np.polyder(coeff_y), tau),
            np.polyval(np.polyder(coeff_z), tau)
        ))

        # Return same structure as before
        return TrajectoryPrediction(
            t_ref=self.last_t,
            position=positions[0].copy(),
            velocity=velocities[0].copy(),
            times=self.last_t + tau,
            positions=positions,
            velocities=velocities,
        )
