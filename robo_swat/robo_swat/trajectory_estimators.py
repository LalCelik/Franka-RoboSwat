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


class EKFTrajectoryEstimator:
    """6D EKF with quadratic aerodynamic drag (and optional Magnus spin) + RK4 rollout."""

    def __init__(
        self,
        gravity=(0.0, 9.81, 0.0),
        k_drag=0.13,
        k_magnus=0.0,
        spin_omega=(0.0, 0.0, 0.0),
        process_accel_noise=2.5,
        reset_timeout=0.25,
        jump_gate_m=0.60,
    ):
        """Initialize EKF parameters and state."""
        self.g = np.asarray(gravity, dtype=float)
        self.k_drag = float(k_drag)
        self.k_magnus = float(k_magnus)
        self.omega = np.asarray(spin_omega, dtype=float)
        self.q_accel = float(process_accel_noise)
        self.reset_timeout = float(reset_timeout)
        self.jump_gate_m = float(jump_gate_m)

        self.H = np.hstack((np.eye(3), np.zeros((3, 3))))
        self.omega_skew = np.array([
            [0.0, -self.omega[2], self.omega[1]],
            [self.omega[2], 0.0, -self.omega[0]],
            [-self.omega[1], self.omega[0], 0.0],
        ])

        self.reset()

    def reset(self):
        """Clear filter state for a new throw."""
        self.x = np.zeros(6, dtype=float)
        self.P = np.eye(6, dtype=float) * 100.0
        self.last_t = None
        self.prev_pos = None
        self.num_updates = 0

    def _measurement_cov(self, z_depth):
        """Build 3x3 measurement covariance R scaled with RealSense depth^2."""
        z = max(float(z_depth), 0.2)
        sigma_xy = 0.005 + 0.003 * z
        sigma_z = 0.005 + 0.015 * (z ** 2)
        return np.diag([sigma_xy ** 2, sigma_xy ** 2, sigma_z ** 2])

    def _dynamics(self, state):
        """Compute continuous-time derivative [v, g - k_d * ||v|| * v + k_m * (omega x v)]."""
        v = state[3:6]
        speed = float(np.linalg.norm(v))
        accel = self.g - self.k_drag * speed * v
        if self.k_magnus != 0.0:
            accel = accel + self.k_magnus * np.cross(self.omega, v)
        return np.concatenate((v, accel))

    def _rk4_step(self, state, dt):
        """Advance state by dt using 4th-order Runge-Kutta."""
        k1 = self._dynamics(state)
        k2 = self._dynamics(state + 0.5 * dt * k1)
        k3 = self._dynamics(state + 0.5 * dt * k2)
        k4 = self._dynamics(state + dt * k3)
        return state + (dt / 6.0) * (k1 + 2.0 * k2 + 2.0 * k3 + k4)

    def _state_jacobian(self, state):
        """Continuous-time Jacobian df/dx."""
        v = state[3:6]
        speed = float(np.linalg.norm(v))
        A = np.zeros((6, 6), dtype=float)
        A[0:3, 3:6] = np.eye(3)

        if speed > 1e-6:
            dv_dv = -self.k_drag * (speed * np.eye(3) + np.outer(v, v) / speed)
        else:
            dv_dv = np.zeros((3, 3), dtype=float)

        if self.k_magnus != 0.0:
            dv_dv = dv_dv + self.k_magnus * self.omega_skew

        A[3:6, 3:6] = dv_dv
        return A

    def _process_noise(self, dt):
        """Discrete white-noise acceleration process covariance Q(dt)."""
        q = self.q_accel
        dt2 = dt * dt
        dt3 = dt2 * dt
        eye3 = np.eye(3)
        Q = np.zeros((6, 6), dtype=float)
        Q[0:3, 0:3] = (dt3 / 3.0) * q * eye3
        Q[0:3, 3:6] = (dt2 / 2.0) * q * eye3
        Q[3:6, 0:3] = (dt2 / 2.0) * q * eye3
        Q[3:6, 3:6] = dt * q * eye3
        return Q

    def _predict_state_and_cov(self, dt, max_substep=0.004):
        """Propagate state with RK4 substeps and covariance with 2nd-order transition."""
        n_steps = max(1, int(np.ceil(dt / max_substep)))
        h = dt / n_steps
        F_total = np.eye(6, dtype=float)
        x_curr = self.x.copy()
        eye6 = np.eye(6, dtype=float)

        for _ in range(n_steps):
            A = self._state_jacobian(x_curr)
            Ah = A * h
            F_step = eye6 + Ah + 0.5 * (Ah @ Ah)
            F_total = F_step @ F_total
            x_curr = self._rk4_step(x_curr, h)

        self.x = x_curr
        self.P = F_total @ self.P @ F_total.T + self._process_noise(dt)

    def update(self, pos, t):
        """Ingest a 3D detection (x, y, z) at timestamp t [s]."""
        z = np.asarray(pos, dtype=float)
        t = float(t)

        if self.last_t is not None:
            dt = t - self.last_t
            # if dt <= 0.0 or dt > self.reset_timeout:
            if dt > self.reset_timeout:
                self.reset()
        else:
            dt = 0.0

        # Frame 1: initialize position only
        if self.num_updates == 0:
            self.x[0:3] = z
            self.x[3:6] = 0.0
            R = self._measurement_cov(z[2])
            self.P = np.zeros((6, 6), dtype=float)
            self.P[0:3, 0:3] = R
            self.P[3:6, 3:6] = np.eye(3) * 100.0
            self.last_t = t
            self.prev_pos = z.copy()
            self.num_updates = 1
            return

        # Frame 2: initialize velocity from finite difference (usable immediately)
        if self.num_updates == 1:
            dt = t - self.last_t
            v0 = (z - self.prev_pos) / max(dt, 1e-3)
            self.x[0:3] = z
            self.x[3:6] = v0
            R = self._measurement_cov(z[2])
            self.P = np.zeros((6, 6), dtype=float)
            self.P[0:3, 0:3] = R
            self.P[3:6, 3:6] = (2.0 * R) / max(dt ** 2, 1e-4) + np.eye(3) * 1.0
            self.last_t = t
            self.prev_pos = z.copy()
            self.num_updates = 2
            return

        # Frame 3+: EKF predict + update
        dt = t - self.last_t
        self._predict_state_and_cov(dt)

        # Outlier / new-throw gate
        if np.linalg.norm(z - self.x[0:3]) > self.jump_gate_m:
            self.reset()
            self.update(z, t)
            return

        R = self._measurement_cov(z[2])
        y = z - self.H @ self.x
        S = self.H @ self.P @ self.H.T + R
        K = np.linalg.solve(S.T, (self.P @ self.H.T).T).T

        self.x = self.x + K @ y
        I_KH = np.eye(6) - K @ self.H
        self.P = I_KH @ self.P @ I_KH.T + K @ R @ K.T

        self.last_t = t
        self.prev_pos = z.copy()
        self.num_updates += 1

    def predict(self, horizon_s=0.20, dt_step=0.004):
        """Roll out current state using RK4 steps. Returns TrajectoryPrediction or None."""
        if self.num_updates < 2 or self.last_t is None:
            return None

        n_steps = max(1, int(np.ceil(horizon_s / dt_step)))
        h = horizon_s / n_steps

        times = np.empty(n_steps + 1, dtype=float)
        positions = np.empty((n_steps + 1, 3), dtype=float)
        velocities = np.empty((n_steps + 1, 3), dtype=float)

        state = self.x.copy()
        times[0] = self.last_t
        positions[0] = state[0:3]
        velocities[0] = state[3:6]

        for i in range(1, n_steps + 1):
            state = self._rk4_step(state, h)
            times[i] = self.last_t + i * h
            positions[i] = state[0:3]
            velocities[i] = state[3:6]

        return TrajectoryPrediction(
            t_ref=self.last_t,
            position=self.x[0:3].copy(),
            velocity=self.x[3:6].copy(),
            times=times,
            positions=positions,
            velocities=velocities,
        )


class WLSTrajectoryEstimator:

    def __init__(
        self,
        window_size=8, # buffer size
        min_frames=4, # at least this amount before predicting
        recency_tau_s=0.10, # how quickly older points lose weight
        reset_timeout=0.25, # Reset if detections are separated by too much time
        ridge=1e-8, # regularization to stabilize fitting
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
        """store newly detected 3D positions."""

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

    def predict(self, horizon_s=0.5, dt_step=0.004):
        """Fit a weighted quadratic in 2D and predict future positions."""

        if self.points_2d is None or self.last_t is None:
            return None

        times = np.array([item[0] for item in self.buffer], dtype=float)
        points = np.array([item[1] for item in self.buffer], dtype=float)

        pts_2d = self.points_2d

        # 1. Relative timestamps
        tau = times - self.last_t

        # 2. Recency weighting
        age = self.last_t - times
        w_time = np.exp(-age / self.recency_tau_s)

        # 3. Depth-dependent weighting
        depths = np.maximum(points[:, 2], 0.2)

        sigma_z = 0.005 + 0.015 * (depths**2)
        w_depth = 1.0 / (sigma_z**2)

        # w = w_time * w_depth
        w = w_time
        w = w / np.max(w)

        # 4. Construct quadratic design matrix
        A = np.column_stack((np.ones_like(tau), tau, tau**2))

        # 5. Weighted Least Squares
        sqrt_w = np.sqrt(w)

        Aw = A * sqrt_w[:, None]
        Bw = pts_2d * sqrt_w[:, None]

        ATA = Aw.T @ Aw + self.ridge * np.eye(3)
        ATP = Aw.T @ Bw

        # Coefficients: rows [c0, c1, c2], columns [x, y]
        self.coeffs = np.linalg.solve(ATA, ATP)

        c0 = self.coeffs[0]
        c1 = self.coeffs[1]
        c2 = self.coeffs[2]

        # 6. Generate future timestamps
        n_steps = max(1, int(np.ceil(horizon_s / dt_step)))

        future_tau = np.linspace(0.0, horizon_s, n_steps + 1)

        # 7. Predict 2D positions
        positions_2d = (
            c0[None, :]
            + future_tau[:, None] * c1[None, :]
            + future_tau[:, None] ** 2 * c2[None, :]
        )

        # 8. Predict 2D velocities
        velocities_2d = c1[None, :] + 2.0 * future_tau[:, None] * c2[None, :]

        # 9. Transform 2D predictions back into 3D
        positions_3d = (
            self.plane_origin[None, :]
            + positions_2d[:, 0:1] * self.plane_u[None, :]
            + positions_2d[:, 1:2] * self.plane_v[None, :]
        )

        velocities_3d = (
            velocities_2d[:, 0:1] * self.plane_u[None, :]
            + velocities_2d[:, 1:2] * self.plane_v[None, :]
        )

        return TrajectoryPrediction(
            t_ref=self.last_t,
            position=positions_3d[0].copy(),
            velocity=velocities_3d[0].copy(),
            times=self.last_t + future_tau,
            positions=positions_3d,
            velocities=velocities_3d,
            positions_2d=positions_2d,
            velocities_2d=velocities_2d,
        )
