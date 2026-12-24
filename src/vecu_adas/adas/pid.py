"""Lesson 9 discrete PID controller with anti-windup and filtered derivative."""

from __future__ import annotations

from dataclasses import dataclass


@dataclass(frozen=True)
class PidConfig:
    """PID tuning gains, output limits, and derivative low-pass filter constant."""

    kp: float
    ki: float
    kd: float = 0.0
    output_min: float = -8.0
    output_max: float = 4.0
    derivative_filter_tau_s: float = 0.05

    def __post_init__(self) -> None:
        if self.output_min >= self.output_max:
            raise ValueError("output_min must be strictly less than output_max")
        if self.derivative_filter_tau_s < 0.0:
            raise ValueError("derivative_filter_tau_s must be non-negative")


class PidController:
    """Discrete-time PID controller with conditional-integration anti-windup."""

    def __init__(self, config: PidConfig) -> None:
        self.config = config
        self._integral = 0.0
        self._prev_error = 0.0
        self._filtered_deriv = 0.0
        self._has_prev = False

    def reset(self) -> None:
        self._integral = 0.0
        self._prev_error = 0.0
        self._filtered_deriv = 0.0
        self._has_prev = False

    def step(self, error: float, dt_s: float) -> float:
        """Compute saturated PID control output for ``error = setpoint - measured``."""
        if dt_s <= 0.0:
            raise ValueError(f"dt_s must be positive, got {dt_s}")

        cfg = self.config
        e = float(error)

        if not self._has_prev:
            raw_d = 0.0
            self._has_prev = True
        else:
            raw_d = (e - self._prev_error) / dt_s

        if cfg.derivative_filter_tau_s > 0.0:
            alpha = dt_s / (cfg.derivative_filter_tau_s + dt_s)
            self._filtered_deriv += alpha * (raw_d - self._filtered_deriv)
        else:
            self._filtered_deriv = raw_d

        # Candidate integral update (committed only if not saturating in same direction).
        candidate_i = self._integral + e * dt_s
        unclamped = cfg.kp * e + cfg.ki * candidate_i + cfg.kd * self._filtered_deriv
        clamped = max(cfg.output_min, min(cfg.output_max, unclamped))

        pushing_high = unclamped > cfg.output_max and e > 0.0
        pushing_low = unclamped < cfg.output_min and e < 0.0
        if not (pushing_high or pushing_low):
            self._integral = candidate_i

        self._prev_error = e
        return clamped
