"""Lesson 10 ADAS ECU: ACC, AEB, and supervisory finite-state machine (FSM).

STRICT ARCHITECTURAL SEPARATION:
This module never imports from ``vecu_adas.plant`` and never reads hidden
ground-truth vehicle or target states. It receives only ``AdasInput`` populated
from Virtual CAN messages (Sensor ECU estimates, driver commands, and Actuation
ECU diagnostics).
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Literal

from .pid import PidConfig, PidController
from .risk import RiskConfig, RiskEstimate, estimate_collision_risk

AdasMode = Literal[
    "OFF",
    "STANDBY",
    "ACC_SPEED",
    "ACC_FOLLOW",
    "AEB_WARN",
    "AEB_PARTIAL",
    "AEB_FULL",
    "FAULT",
]


@dataclass(frozen=True)
class AdasConfig:
    """Parameters for ACC, AEB, supervisory FSM, and nominal inverse dynamics."""

    # Nominal vehicle parameters (owned by ADAS calibration, NOT plant state)
    nominal_mass_kg: float = 1500.0
    nominal_wheel_radius_m: float = 0.32
    nominal_drag_factor: float = 0.391
    nominal_crr: float = 0.011
    gravity_mps2: float = 9.81

    # ACC headway & comfort limits
    standstill_distance_m: float = 4.0
    default_time_gap_s: float = 1.6
    gap_gain_kp: float = 0.35
    gap_gain_kv: float = 0.75
    acc_max_accel_mps2: float = 2.0
    acc_max_decel_mps2: float = 4.0

    # AEB braking targets
    aeb_partial_decel_mps2: float = 4.5
    aeb_full_decel_mps2: float = 8.5
    aeb_hold_brake_nm: float = 2500.0
    aeb_enabled: bool = True

    # Supervisory FSM / PID / risk configs
    speed_pid: PidConfig = PidConfig(
        kp=0.9,
        ki=0.18,
        kd=0.05,
        output_min=-4.0,
        output_max=2.0,
        derivative_filter_tau_s=0.08,
    )
    risk: RiskConfig = RiskConfig()
    max_brake_torque_nm: float = 8000.0
    max_drive_torque_nm: float = 2400.0


@dataclass(frozen=True)
class AdasInput:
    """Sanitized inputs delivered to the ADAS ECU over Virtual CAN."""

    timestamp_s: float
    ego_speed_est_mps: float
    track_valid: bool
    track_stale: bool
    filtered_range_m: float | None
    filtered_range_rate_mps: float | None
    acc_enabled: bool
    acc_set_speed_mps: float
    time_gap_s: float | None = None
    driver_override: bool = False
    actuation_degraded: bool = False
    actuation_timeout: bool = False


@dataclass(frozen=True)
class AdasOutput:
    """Control command and status published by the ADAS ECU onto Virtual CAN."""

    mode: AdasMode
    target_accel_mps2: float
    drive_torque_demand_nm: float
    brake_torque_demand_nm: float
    collision_warning: bool
    aeb_active: bool
    risk: RiskEstimate


class AdasECU:
    """Supervisory ADAS ECU running ACC (speed + headway) and AEB with FSM."""

    def __init__(self, config: AdasConfig | None = None) -> None:
        self.config = config if config is not None else AdasConfig()
        self._speed_pid = PidController(self.config.speed_pid)
        self._mode: AdasMode = "OFF"
        self._aeb_latched_stop = False

    @property
    def mode(self) -> AdasMode:
        return self._mode

    def reset(self) -> None:
        self._speed_pid.reset()
        self._mode = "OFF"
        self._aeb_latched_stop = False

    def _accel_to_torques(self, target_accel_mps2: float, ego_speed_mps: float) -> tuple[float, float]:
        """Convert desired longitudinal acceleration to drive/brake wheel torque [N*m]."""
        cfg = self.config
        v = max(0.0, ego_speed_mps)
        # Feedforward resistive force estimate (drag + rolling resistance).
        f_drag = cfg.nominal_drag_factor * v * v
        f_rr = cfg.nominal_crr * cfg.nominal_mass_kg * cfg.gravity_mps2 if v > 0.05 else 0.0
        f_cmd = cfg.nominal_mass_kg * target_accel_mps2 + f_drag + f_rr

        if f_cmd >= 0.0:
            drive_nm = min(cfg.max_drive_torque_nm, f_cmd * cfg.nominal_wheel_radius_m)
            return drive_nm, 0.0
        brake_nm = min(cfg.max_brake_torque_nm, -f_cmd * cfg.nominal_wheel_radius_m)
        return 0.0, brake_nm

    def step(self, dt_s: float, inp: AdasInput) -> AdasOutput:
        """Execute one ADAS control cycle from sanitized CAN inputs."""
        if dt_s <= 0.0:
            raise ValueError(f"dt_s must be positive, got {dt_s}")

        cfg = self.config
        ego_v = max(0.0, inp.ego_speed_est_mps)
        time_gap = cfg.default_time_gap_s if inp.time_gap_s is None else max(0.6, inp.time_gap_s)

        risk = estimate_collision_risk(
            range_m=inp.filtered_range_m if inp.track_valid else None,
            range_rate_mps=inp.filtered_range_rate_mps if inp.track_valid else None,
            ego_speed_mps=ego_v,
            config=cfg.risk,
        )

        # Release AEB standstill latch if driver overrides or lead pulls clear.
        if self._aeb_latched_stop:
            clear_lead = (
                not inp.track_valid
                or (inp.filtered_range_m is not None and inp.filtered_range_m > cfg.standstill_distance_m + 3.0)
                or (inp.filtered_range_rate_mps is not None and inp.filtered_range_rate_mps > 0.5)
            )
            if inp.driver_override or clear_lead:
                self._aeb_latched_stop = False

        # Latch AEB_FULL until standstill once full emergency braking has engaged
        # (unless the driver overrides or the obstacle clears / pulls away).
        if self._mode == "AEB_FULL" and inp.track_valid and not inp.driver_override:
            self._aeb_latched_stop = True

        # --- Highest priority: AEB (active even if ACC is OFF) ---
        if cfg.aeb_enabled and (risk.full_brake or self._aeb_latched_stop):
            self._mode = "AEB_FULL"
            self._speed_pid.reset()
            if ego_v < 0.25 and inp.track_valid:
                self._aeb_latched_stop = True
                return AdasOutput(
                    mode=self._mode,
                    target_accel_mps2=-cfg.aeb_full_decel_mps2,
                    drive_torque_demand_nm=0.0,
                    brake_torque_demand_nm=min(cfg.max_brake_torque_nm, cfg.aeb_hold_brake_nm),
                    collision_warning=True,
                    aeb_active=True,
                    risk=risk,
                )
            drive_nm, brake_nm = self._accel_to_torques(-cfg.aeb_full_decel_mps2, ego_v)
            return AdasOutput(
                mode=self._mode,
                target_accel_mps2=-cfg.aeb_full_decel_mps2,
                drive_torque_demand_nm=drive_nm,
                brake_torque_demand_nm=brake_nm,
                collision_warning=True,
                aeb_active=True,
                risk=risk,
            )

        if cfg.aeb_enabled and risk.partial_brake:
            self._mode = "AEB_PARTIAL"
            self._speed_pid.reset()
            drive_nm, brake_nm = self._accel_to_torques(-cfg.aeb_partial_decel_mps2, ego_v)
            return AdasOutput(
                mode=self._mode,
                target_accel_mps2=-cfg.aeb_partial_decel_mps2,
                drive_torque_demand_nm=drive_nm,
                brake_torque_demand_nm=brake_nm,
                collision_warning=True,
                aeb_active=True,
                risk=risk,
            )

        # --- Actuation timeout or critical sensor fault ---
        if inp.actuation_timeout:
            self._mode = "FAULT"
            self._speed_pid.reset()
            return AdasOutput(
                mode=self._mode,
                target_accel_mps2=0.0,
                drive_torque_demand_nm=0.0,
                brake_torque_demand_nm=0.0,
                collision_warning=risk.warn,
                aeb_active=False,
                risk=risk,
            )

        if inp.driver_override:
            self._mode = "STANDBY"
            self._speed_pid.reset()
            return AdasOutput(
                mode=self._mode,
                target_accel_mps2=0.0,
                drive_torque_demand_nm=0.0,
                brake_torque_demand_nm=0.0,
                collision_warning=risk.warn,
                aeb_active=False,
                risk=risk,
            )

        if not inp.acc_enabled:
            self._mode = "AEB_WARN" if (cfg.aeb_enabled and risk.warn) else "OFF"
            self._speed_pid.reset()
            return AdasOutput(
                mode=self._mode,
                target_accel_mps2=0.0,
                drive_torque_demand_nm=0.0,
                brake_torque_demand_nm=0.0,
                collision_warning=risk.warn,
                aeb_active=False,
                risk=risk,
            )

        # --- ACC Speed Control ---
        a_speed = self._speed_pid.step(inp.acc_set_speed_mps - ego_v, dt_s)
        target_accel = a_speed
        mode: AdasMode = "ACC_SPEED"

        # --- ACC Headway Following (smooth min-select with speed cruise) ---
        if inp.track_valid and inp.filtered_range_m is not None and inp.filtered_range_rate_mps is not None:
            desired_gap = cfg.standstill_distance_m + time_gap * ego_v
            gap_error = inp.filtered_range_m - desired_gap
            a_follow = cfg.gap_gain_kp * gap_error + cfg.gap_gain_kv * inp.filtered_range_rate_mps
            a_follow = max(-cfg.acc_max_decel_mps2, min(cfg.acc_max_accel_mps2, a_follow))
            if a_follow < a_speed:
                target_accel = a_follow
                mode = "ACC_FOLLOW"

        if cfg.aeb_enabled and risk.warn:
            mode = "AEB_WARN"

        target_accel = max(-cfg.acc_max_decel_mps2, min(cfg.acc_max_accel_mps2, target_accel))
        self._mode = mode
        drive_nm, brake_nm = self._accel_to_torques(target_accel, ego_v)
        return AdasOutput(
            mode=self._mode,
            target_accel_mps2=target_accel,
            drive_torque_demand_nm=drive_nm,
            brake_torque_demand_nm=brake_nm,
            collision_warning=risk.warn,
            aeb_active=False,
            risk=risk,
        )
