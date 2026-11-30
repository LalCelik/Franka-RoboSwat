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
            if dt <= 0.0 or dt > self.reset_timeout:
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
        """Append detection and refit weighted quadratic curve when enough frames exist."""
        z = np.asarray(pos, dtype=float)
        t = float(t)

        if self.last_t is not None:
            dt = t - self.last_t
            if dt <= 0.0 or dt > self.reset_timeout:
                self.reset()

        self.buffer.append((t, z))
        self.last_t = t

        if len(self.buffer) < self.min_frames:
            self.coeffs = None
            return

        times = np.array([item[0] for item in self.buffer], dtype=float)
        pts = np.array([item[1] for item in self.buffer], dtype=float)  # (N, 3)

        # Shift time relative to latest frame so tau <= 0 and matrix is well-conditioned
        tau = times - self.last_t

        # Weight newer frames higher and down-weight distant frames (RealSense error ~ z^2)
        w_time = np.exp(tau / self.recency_tau_s)
        depths = np.maximum(pts[:, 2], 0.2)
        sigma_z = 0.005 + 0.015 * (depths ** 2)
        w_depth = 1.0 / (sigma_z ** 2)

        w = w_time * w_depth
        w = w / np.max(w)

        A = np.column_stack((np.ones_like(tau), tau, tau ** 2))  # (N, 3)
        Aw = A * w[:, None]
        ATA = A.T @ Aw + self.ridge * np.eye(3)
        ATP = Aw.T @ pts  # (3, 3)
        self.coeffs = np.linalg.solve(ATA, ATP)

    def predict(self, horizon_s=0.20, dt_step=0.004):
        """Evaluate fitted quadratic over [0, horizon_s]. Returns TrajectoryPrediction or None."""
        if self.coeffs is None or self.last_t is None:
            return None

        c0, c1, c2 = self.coeffs[0], self.coeffs[1], self.coeffs[2]
        n_steps = max(1, int(np.ceil(horizon_s / dt_step)))
        tau = np.linspace(0.0, horizon_s, n_steps + 1)

        positions = c0[None, :] + tau[:, None] * c1[None, :] + (tau[:, None] ** 2) * c2[None, :]
        velocities = c1[None, :] + 2.0 * tau[:, None] * c2[None, :]

        return TrajectoryPrediction(
            t_ref=self.last_t,
            position=c0.copy(),
            velocity=c1.copy(),
            times=self.last_t + tau,
            positions=positions,
            velocities=velocities,
        )