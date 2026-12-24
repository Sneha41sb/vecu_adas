"""Lesson 8 Actuation ECU: first-order powertrain lag, limits, distribution, diagnostics.

The Actuation ECU sits between the ADAS ECU (via Virtual CAN) and the physical
vehicle plant. It enforces:

1. **First-order actuator response** (exact ZOH solution):

       tau * d(u_actual)/dt + u_actual = u_cmd

   used for powertrain drive torque (``powertrain_tau_s``) and optionally for
   upstream brake command shaping (``brake_cmd_tau_s``). Note that when the
   plant already runs Stage 2D hydraulic lag, keep ``brake_cmd_tau_s = 0.0`` so
   caliper lag is not double-counted.

2. **Physical limits & brake-override priority:**
   - If brake torque is commanded (> 0), drive torque is forced to zero.
   - Drive and brake commands are saturated to hardware limits and slew-rate
     limited to protect the drivetrain/hydraulics.

3. **Watchdog timeout & diagnostics:**
   - If no valid command arrives within ``command_timeout_s``, drive torque
     ramps safely to zero and ``command_timeout`` is flagged.
   - Thermal warnings, brake fade warnings, actuator saturation, and faulted
     efficiency (for fault injection) are reported back onto Virtual CAN.
"""

from __future__ import annotations

import math
from dataclasses import dataclass


def first_order_lag_step(
    current: float,
    target: float,
    tau_s: float,
    dt_s: float,
) -> float:
    """Exact zero-order-hold step for ``tau * dx/dt + x = target``.

    If ``tau_s == 0.0``, returns ``target`` immediately (ideal/pass-through).
    """
    if dt_s <= 0.0:
        raise ValueError(f"dt_s must be positive, got {dt_s}")
    if tau_s < 0.0:
        raise ValueError(f"tau_s must be non-negative, got {tau_s}")
    if tau_s == 0.0:
        return float(target)
    alpha = 1.0 - math.exp(-dt_s / tau_s)
    return float(current) + (float(target) - float(current)) * alpha


@dataclass(frozen=True)
class CornerTorques:
    """Per-wheel torque commands [N*m] ordered as (fl, fr, rl, rr)."""

    fl: float = 0.0
    fr: float = 0.0
    rl: float = 0.0
    rr: float = 0.0

    @property
    def total(self) -> float:
        return self.fl + self.fr + self.rl + self.rr


@dataclass(frozen=True)
class ActuationConfig:
    """Hardware limits, time constants, distribution, and diagnostic thresholds.

    Attributes:
        powertrain_tau_s: First-order powertrain torque build-up lag [s].
        brake_cmd_tau_s: Optional upstream brake command lag [s]. Leave at 0.0
            when Stage 2D plant hydraulics are active.
        max_drive_torque_nm: Maximum total wheel drive torque [N*m].
        max_brake_torque_nm: Maximum total wheel brake torque [N*m].
        max_drive_rate_nm_per_s: Maximum drive torque slew rate [N*m/s].
        max_brake_rate_nm_per_s: Maximum brake torque slew rate [N*m/s].
        drive_front_bias: Fraction of drive torque sent to front axle [0, 1].
            Default 1.0 represents FWD; 0.0 represents RWD; 0.5 represents AWD.
        brake_front_bias: Fraction of brake torque sent to front axle [0, 1].
        command_timeout_s: Watchdog timeout for stale/missing ADAS commands [s].
        thermal_warning_c: Disc temperature warning threshold [deg C].
        fade_warning_threshold: Fade factor below which warning asserts [-].
    """

    powertrain_tau_s: float = 0.15
    brake_cmd_tau_s: float = 0.0
    max_drive_torque_nm: float = 2400.0
    max_brake_torque_nm: float = 8000.0
    max_drive_rate_nm_per_s: float = 6000.0
    max_brake_rate_nm_per_s: float = 40000.0
    drive_front_bias: float = 1.0
    brake_front_bias: float = 0.65
    command_timeout_s: float = 0.25
    thermal_warning_c: float = 150.0
    fade_warning_threshold: float = 0.90

    def __post_init__(self) -> None:
        if self.powertrain_tau_s < 0.0:
            raise ValueError(f"powertrain_tau_s must be >= 0, got {self.powertrain_tau_s}")
        if self.brake_cmd_tau_s < 0.0:
            raise ValueError(f"brake_cmd_tau_s must be >= 0, got {self.brake_cmd_tau_s}")
        if self.max_drive_torque_nm <= 0.0:
            raise ValueError(f"max_drive_torque_nm must be > 0, got {self.max_drive_torque_nm}")
        if self.max_brake_torque_nm <= 0.0:
            raise ValueError(f"max_brake_torque_nm must be > 0, got {self.max_brake_torque_nm}")
        if self.max_drive_rate_nm_per_s <= 0.0:
            raise ValueError(
                f"max_drive_rate_nm_per_s must be > 0, got {self.max_drive_rate_nm_per_s}"
            )
        if self.max_brake_rate_nm_per_s <= 0.0:
            raise ValueError(
                f"max_brake_rate_nm_per_s must be > 0, got {self.max_brake_rate_nm_per_s}"
            )
        if not (0.0 <= self.drive_front_bias <= 1.0):
            raise ValueError(f"drive_front_bias must lie in [0, 1], got {self.drive_front_bias}")
        if not (0.0 <= self.brake_front_bias <= 1.0):
            raise ValueError(f"brake_front_bias must lie in [0, 1], got {self.brake_front_bias}")
        if self.command_timeout_s <= 0.0:
            raise ValueError(f"command_timeout_s must be > 0, got {self.command_timeout_s}")
        if not (0.0 < self.fade_warning_threshold <= 1.0):
            raise ValueError(
                f"fade_warning_threshold must lie in (0, 1], got {self.fade_warning_threshold}"
            )


@dataclass(frozen=True)
class ActuationCommand:
    """Total longitudinal torque request received by the Actuation ECU."""

    drive_torque_demand_nm: float = 0.0
    brake_torque_demand_nm: float = 0.0
    valid: bool = True
    driver_override: bool = False


@dataclass(frozen=True)
class ActuationStatus:
    """Actual per-wheel commands and diagnostics produced by the Actuation ECU."""

    drive_torques_nm: CornerTorques
    brake_torques_nm: CornerTorques
    total_drive_torque_nm: float
    total_brake_torque_nm: float
    drive_saturated: bool
    brake_saturated: bool
    brake_override_active: bool
    command_timeout: bool
    thermal_warning: bool
    fade_warning: bool
    degraded_mode: bool
    fault_codes: tuple[str, ...]


class ActuationECU:
    """Virtual Actuation ECU translating total torque commands to 4-wheel outputs."""

    def __init__(self, config: ActuationConfig | None = None) -> None:
        self.config = config if config is not None else ActuationConfig()
        self._drive_state_nm = 0.0
        self._brake_state_nm = 0.0
        self._time_since_valid_cmd_s = 0.0
        self._last_valid_cmd = ActuationCommand(valid=False)
        self._drive_efficiency = 1.0
        self._brake_efficiency = 1.0

    def set_fault_efficiencies(
        self,
        *,
        drive_efficiency: float = 1.0,
        brake_efficiency: float = 1.0,
    ) -> None:
        """Inject actuator efficiency faults in [0, 1] (1.0 = healthy)."""
        if not (0.0 <= drive_efficiency <= 1.0):
            raise ValueError(f"drive_efficiency must lie in [0, 1], got {drive_efficiency}")
        if not (0.0 <= brake_efficiency <= 1.0):
            raise ValueError(f"brake_efficiency must lie in [0, 1], got {brake_efficiency}")
        self._drive_efficiency = float(drive_efficiency)
        self._brake_efficiency = float(brake_efficiency)

    def reset(self) -> None:
        """Reset internal actuator lags and diagnostic timers."""
        self._drive_state_nm = 0.0
        self._brake_state_nm = 0.0
        self._time_since_valid_cmd_s = 0.0
        self._last_valid_cmd = ActuationCommand(valid=False)

    @staticmethod
    def _split_axle(total_torque_nm: float, front_bias: float) -> CornerTorques:
        front_each = 0.5 * front_bias * total_torque_nm
        rear_each = 0.5 * (1.0 - front_bias) * total_torque_nm
        return CornerTorques(fl=front_each, fr=front_each, rl=rear_each, rr=rear_each)

    @staticmethod
    def _rate_limit(current: float, target: float, max_rate: float, dt_s: float) -> float:
        max_delta = max_rate * dt_s
        delta = target - current
        if delta > max_delta:
            return current + max_delta
        if delta < -max_delta:
            return current - max_delta
        return target

    def step(
        self,
        dt_s: float,
        command: ActuationCommand | None,
        *,
        max_disc_temp_c: float | None = None,
        min_fade_factor: float | None = None,
        abs_active: bool = False,
    ) -> ActuationStatus:
        """Advance actuator states and produce per-wheel torque commands and diagnostics."""
        if dt_s <= 0.0:
            raise ValueError(f"dt_s must be positive, got {dt_s}")

        cfg = self.config
        if command is not None and command.valid:
            self._last_valid_cmd = command
            self._time_since_valid_cmd_s = 0.0
            active_cmd = command
        else:
            self._time_since_valid_cmd_s += dt_s
            active_cmd = self._last_valid_cmd

        timeout = self._time_since_valid_cmd_s >= cfg.command_timeout_s
        faults: list[str] = []

        if timeout:
            raw_drive = 0.0
            raw_brake = 0.0
            faults.append("CMD_TIMEOUT")
        else:
            raw_drive = float(active_cmd.drive_torque_demand_nm)
            raw_brake = float(active_cmd.brake_torque_demand_nm)
            if raw_drive < 0.0 or raw_brake < 0.0:
                faults.append("INVALID_NEG_CMD")
                raw_drive = max(0.0, raw_drive)
                raw_brake = max(0.0, raw_brake)

        # Brake always takes priority over drive torque.
        brake_override = raw_brake > 1e-6 and raw_drive > 1e-6
        if brake_override:
            raw_drive = 0.0

        drive_saturated = raw_drive > cfg.max_drive_torque_nm
        brake_saturated = raw_brake > cfg.max_brake_torque_nm
        target_drive = min(raw_drive, cfg.max_drive_torque_nm)
        target_brake = min(raw_brake, cfg.max_brake_torque_nm)

        if drive_saturated:
            faults.append("DRIVE_SAT")
        if brake_saturated:
            faults.append("BRAKE_SAT")

        # Slew-rate limit followed by exact first-order actuator response.
        drive_rl = self._rate_limit(
            self._drive_state_nm, target_drive, cfg.max_drive_rate_nm_per_s, dt_s
        )
        brake_rl = self._rate_limit(
            self._brake_state_nm, target_brake, cfg.max_brake_rate_nm_per_s, dt_s
        )

        self._drive_state_nm = max(
            0.0, first_order_lag_step(self._drive_state_nm, drive_rl, cfg.powertrain_tau_s, dt_s)
        )
        self._brake_state_nm = max(
            0.0, first_order_lag_step(self._brake_state_nm, brake_rl, cfg.brake_cmd_tau_s, dt_s)
        )

        out_drive = self._drive_state_nm * self._drive_efficiency
        out_brake = self._brake_state_nm * self._brake_efficiency

        if self._drive_efficiency < 1.0:
            faults.append("DRIVE_DEGRADED")
        if self._brake_efficiency < 1.0:
            faults.append("BRAKE_DEGRADED")

        thermal_warning = max_disc_temp_c is not None and max_disc_temp_c >= cfg.thermal_warning_c
        fade_warning = (
            min_fade_factor is not None and min_fade_factor < cfg.fade_warning_threshold
        )
        if thermal_warning:
            faults.append("THERMAL_WARN")
        if fade_warning:
            faults.append("BRAKE_FADE")
        if abs_active:
            faults.append("ABS_ACTIVE")

        degraded_mode = (
            timeout
            or self._drive_efficiency < 0.999
            or self._brake_efficiency < 0.999
            or fade_warning
        )

        return ActuationStatus(
            drive_torques_nm=self._split_axle(out_drive, cfg.drive_front_bias),
            brake_torques_nm=self._split_axle(out_brake, cfg.brake_front_bias),
            total_drive_torque_nm=out_drive,
            total_brake_torque_nm=out_brake,
            drive_saturated=drive_saturated,
            brake_saturated=brake_saturated,
            brake_override_active=brake_override,
            command_timeout=timeout,
            thermal_warning=thermal_warning,
            fade_warning=fade_warning,
            degraded_mode=degraded_mode,
            fault_codes=tuple(faults),
        )
