"""Lesson 11 2-state constant-velocity Kalman filter (pure Python, no NumPy required).

State vector:
    x = [range_m, range_rate_mps]^T

Discrete-time motion model over step ``dt`` (assuming roughly constant relative
velocity with white-noise relative acceleration ``sigma_a``):
    F = [[1, dt],
         [0,  1]]

    Q = sigma_a^2 * [[dt^4 / 4, dt^3 / 2],
                     [dt^3 / 2, dt^2    ]]

Measurement model (radar directly measures range and range rate):
    z = [z_range_m, z_range_rate_mps]^T,   H = I_2
    R = [[sigma_r^2, 0         ],
         [0,         sigma_v^2]]
"""

from __future__ import annotations

from dataclasses import dataclass


@dataclass(frozen=True)
class KalmanConfig:
    """Noise parameters for the 2-state longitudinal target tracker."""

    accel_process_std_mps2: float = 2.0
    range_meas_std_m: float = 0.6
    range_rate_meas_std_mps: float = 0.35
    init_range_var_m2: float = 4.0
    init_range_rate_var_mps2: float = 4.0

    def __post_init__(self) -> None:
        if self.accel_process_std_mps2 <= 0.0:
            raise ValueError("accel_process_std_mps2 must be positive")
        if self.range_meas_std_m <= 0.0:
            raise ValueError("range_meas_std_m must be positive")
        if self.range_rate_meas_std_mps <= 0.0:
            raise ValueError("range_rate_meas_std_mps must be positive")
        if self.init_range_var_m2 <= 0.0 or self.init_range_rate_var_mps2 <= 0.0:
            raise ValueError("initial variances must be positive")


@dataclass(frozen=True)
class KalmanEstimate:
    """Filtered target state and covariance diagonals."""

    initialized: bool
    range_m: float
    range_rate_mps: float
    range_var_m2: float
    range_rate_var_mps2: float


class KalmanFilter2D:
    """Explicit 2x2 linear Kalman filter for radar range & range-rate tracking."""

    def __init__(self, config: KalmanConfig | None = None) -> None:
        self.config = config if config is not None else KalmanConfig()
        self._initialized = False
        self._x0 = 0.0  # range [m]
        self._x1 = 0.0  # range rate [m/s] (negative = closing)
        # Covariance P = [[p00, p01], [p10, p11]]
        self._p00 = self.config.init_range_var_m2
        self._p01 = 0.0
        self._p10 = 0.0
        self._p11 = self.config.init_range_rate_var_mps2

    @property
    def initialized(self) -> bool:
        return self._initialized

    def reset(self) -> None:
        self._initialized = False
        self._x0 = 0.0
        self._x1 = 0.0
        self._p00 = self.config.init_range_var_m2
        self._p01 = 0.0
        self._p10 = 0.0
        self._p11 = self.config.init_range_rate_var_mps2

    def initialize(self, range_m: float, range_rate_mps: float) -> None:
        """Seed the filter directly from the first valid measurement."""
        self._initialized = True
        self._x0 = float(range_m)
        self._x1 = float(range_rate_mps)
        self._p00 = max(self.config.init_range_var_m2, self.config.range_meas_std_m ** 2)
        self._p01 = 0.0
        self._p10 = 0.0
        self._p11 = max(
            self.config.init_range_rate_var_mps2,
            self.config.range_rate_meas_std_mps ** 2,
        )

    def predict(self, dt_s: float) -> KalmanEstimate:
        """Propagate state x = F x and covariance P = F P F^T + Q forward by dt_s."""
        if dt_s <= 0.0:
            raise ValueError(f"dt_s must be positive, got {dt_s}")
        if not self._initialized:
            return self.estimate()

        # State prediction
        self._x0 = self._x0 + dt_s * self._x1
        # x1 stays constant in constant-velocity model

        # Covariance prediction: F P F^T + Q
        p00, p01, p10, p11 = self._p00, self._p01, self._p10, self._p11
        dt2 = dt_s * dt_s
        dt3 = dt2 * dt_s
        dt4 = dt2 * dt2
        q_scale = self.config.accel_process_std_mps2 ** 2

        fp00 = p00 + dt_s * p10
        fp01 = p01 + dt_s * p11
        fp10 = p10
        fp11 = p11

        self._p00 = fp00 + dt_s * fp01 + q_scale * (0.25 * dt4)
        self._p01 = fp01 + q_scale * (0.5 * dt3)
        self._p10 = fp10 + dt_s * fp11 + q_scale * (0.5 * dt3)
        self._p11 = fp11 + q_scale * dt2

        # Keep covariance numerically symmetric.
        sym = 0.5 * (self._p01 + self._p10)
        self._p01 = sym
        self._p10 = sym

        return self.estimate()

    def update(self, meas_range_m: float, meas_range_rate_mps: float) -> KalmanEstimate:
        """Incorporate a radar measurement z = [range, range_rate] using Joseph-like symmetry."""
        if not self._initialized:
            self.initialize(meas_range_m, meas_range_rate_mps)
            return self.estimate()

        # Innovation y = z - H x (H = I_2)
        y0 = float(meas_range_m) - self._x0
        y1 = float(meas_range_rate_mps) - self._x1

        # Innovation covariance S = P + R
        r00 = self.config.range_meas_std_m ** 2
        r11 = self.config.range_rate_meas_std_mps ** 2
        s00 = self._p00 + r00
        s01 = self._p01
        s10 = self._p10
        s11 = self._p11 + r11

        det = s00 * s11 - s01 * s10
        if det <= 1e-12:
            # Degenerate numerical guard (should never happen with positive R).
            return self.estimate()
        inv_det = 1.0 / det
        si00 = s11 * inv_det
        si01 = -s01 * inv_det
        si10 = -s10 * inv_det
        si11 = s00 * inv_det

        # Kalman gain K = P * S^-1
        k00 = self._p00 * si00 + self._p01 * si10
        k01 = self._p00 * si01 + self._p01 * si11
        k10 = self._p10 * si00 + self._p11 * si10
        k11 = self._p10 * si01 + self._p11 * si11

        # Updated state x = x + K y
        self._x0 += k00 * y0 + k01 * y1
        self._x1 += k10 * y0 + k11 * y1

        # Updated covariance P = (I - K) P
        ik00 = 1.0 - k00
        ik01 = -k01
        ik10 = -k10
        ik11 = 1.0 - k11

        np00 = ik00 * self._p00 + ik01 * self._p10
        np01 = ik00 * self._p01 + ik01 * self._p11
        np10 = ik10 * self._p00 + ik11 * self._p10
        np11 = ik10 * self._p01 + ik11 * self._p11

        sym = 0.5 * (np01 + np10)
        self._p00 = max(1e-9, np00)
        self._p01 = sym
        self._p10 = sym
        self._p11 = max(1e-9, np11)

        return self.estimate()

    def estimate(self) -> KalmanEstimate:
        return KalmanEstimate(
            initialized=self._initialized,
            range_m=self._x0,
            range_rate_mps=self._x1,
            range_var_m2=self._p00,
            range_rate_var_mps2=self._p11,
        )
