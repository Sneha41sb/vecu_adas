"""Lesson 12 Virtual CAN message IDs and chassis/driver signal payloads."""

from __future__ import annotations

from dataclasses import dataclass

# Standard 11-bit arbitration IDs (lower ID == higher bus priority!).
CAN_ID_EGO_CHASSIS = 0x100
CAN_ID_ACTUATION_STATUS = 0x120
CAN_ID_ADAS_CMD = 0x150
CAN_ID_SENSOR_PERCEPTION = 0x200
CAN_ID_DRIVER_INPUT = 0x210


@dataclass(frozen=True)
class EgoChassisMsg:
    """Chassis-level signals broadcast from the plant edge onto CAN.

    Intentionally excludes hidden ground-truth states (true lead range,
    road friction mu, true vehicle velocity, true road grade).
    """

    wheel_speeds_rad_s: tuple[float, float, float, float]
    max_disc_temp_c: float | None
    min_fade_factor: float | None
    abs_active: bool


@dataclass(frozen=True)
class DriverInputMsg:
    """Driver HMI requests broadcast onto CAN."""

    acc_enabled: bool = False
    acc_set_speed_mps: float = 25.0
    time_gap_s: float = 1.6
    driver_override: bool = False
