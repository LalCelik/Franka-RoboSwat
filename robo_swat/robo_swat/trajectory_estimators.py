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
    positions_2d: np.ndarray | None = None
    velocities_2d: np.ndarray | None = None


class WLSTrajectoryEstimator:

    def __init__(
        self,
        window_size=8,
        min_frames=5,
        recency_tau_s=0.30,
        reset_timeout=0.5,
        ridge=1e-8,
    ):
        self.window_size = int(window_size)
        self.min_frames = int(min_frames)
        self.recency_tau_s = float(recency_tau_s)
        self.reset_timeout = float(reset_timeout)
        self.ridge = float(ridge)

        self.buffer = deque(maxlen=self.window_size)
        self.last_t = None

        # Plane parameters
        self.plane_origin = None
        self.plane_u = None
        self.plane_v = None
        self.plane_normal = None

        # Projected measurements
        self.points_2d = None

        # Fitted 2D coefficients: rows [c0, c1, c2], columns [x, y]
        self.coeffs = None

    def reset(self):
        """Clear sliding window and plane information."""

        self.buffer.clear()
        self.last_t = None

        self.plane_origin = None
        self.plane_u = None
        self.plane_v = None
        self.plane_normal = None

        self.points_2d = None
        self.coeffs = None

    def update(self, pos, t):
        """Only store newly detected 3D positions."""

        pos = np.asarray(pos, dtype=float)
        t = float(t)

        if self.last_t is not None:
            dt = t - self.last_t

            if dt <= 0.0 or dt > self.reset_timeout:
                self.reset()

        self.buffer.append((t, pos.copy()))
        self.last_t = t

        # Invalidate previous plane and prediction
        self.points_2d = None
        self.coeffs = None

    def fit_plane(self):
        """Fit a best-fit plane using PCA/SVD and project points into 2D."""

        if len(self.buffer) < self.min_frames:
            return False

        times = np.array([item[0] for item in self.buffer], dtype=float)

        points = np.array([item[1] for item in self.buffer], dtype=float)

        # 1. Calculate centroid
        self.plane_origin = np.mean(points, axis=0)

        # 2. Center the points
        centered = points - self.plane_origin

        # 3. SVD for PCA
        _, singular_values, Vt = np.linalg.svd(centered, full_matrices=False)

        # Need two independent directions to define a plane
        if len(singular_values) < 3 or singular_values[1] < 1e-8:
            self.plane_origin = None
            return False

        # 4. Extract plane coordinate axes
        self.plane_u = Vt[0]
        self.plane_v = Vt[1]
        self.plane_normal = Vt[2]

        # 5. Project 3D points onto the plane coordinates
        self.points_2d = np.column_stack(
            (centered @ self.plane_u, centered @ self.plane_v)
        )

        return True

    def predict(self, horizon_s=0.20, dt_step=0.004):
        if len(self.buffer) < self.min_frames:
            return None

        times = np.array([item[0] for item in self.buffer])
        points = np.array([item[1] for item in self.buffer])

        # Relative time, latest measurement is t = 0
        tau = times - self.last_t

        # Gravity in camera / robot coordinates
        g = np.array([0.0, 0.0, -9.8])

        # Remove expected gravity displacement
        corrected_points = (
            points - 0.5 * tau[:, None]**2 * g
        )

        # Recency weighting
        age = -tau
        w = np.exp(-age / self.recency_tau_s)
        w /= np.max(w)

        # Fit p = p0 + v0 * t
        A = np.column_stack([
            np.ones_like(tau),
            tau
        ])

        sqrt_w = np.sqrt(w)

        Aw = A * sqrt_w[:, None]
        Bw = corrected_points * sqrt_w[:, None]

        # Weighted least squares
        ATA = Aw.T @ Aw
        ATP = Aw.T @ Bw

        coeffs = np.linalg.solve(
            ATA + self.ridge * np.eye(2),
            ATP
        )

        p0 = coeffs[0]
        v0 = coeffs[1]

        # Future trajectory
        n_steps = max(
            1, int(np.ceil(horizon_s / dt_step))
        )

        future_tau = np.linspace(
            0.0, horizon_s, n_steps + 1
        )

        positions = (
            p0[None, :]
            + future_tau[:, None] * v0[None, :]
            + 0.5 * future_tau[:, None]**2 * g
        )

        velocities = (
            v0[None, :]
            + future_tau[:, None] * g
        )

        return TrajectoryPrediction(
            t_ref=self.last_t,
            position=positions[0].copy(),
            velocity=velocities[0].copy(),
            times=self.last_t + future_tau,
            positions=positions,
            velocities=velocities,
        )