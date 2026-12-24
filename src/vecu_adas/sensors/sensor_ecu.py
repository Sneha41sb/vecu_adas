"""Sensor ECU fusing radar + ego wheel-speed sensing through a Kalman filter.

Architectural boundary: the Sensor ECU models physical measurement acquisition
at the sensor interface. Downstream ADAS ECUs receive only ``SensorOutput``
(via Virtual CAN) and never access raw plant or target ground-truth states.
"""

from __future__ import annotations

import random
from dataclasses import dataclass

from .kalman import KalmanConfig, KalmanFilter2D
from .radar import RadarConfig, RadarSensor


@dataclass(frozen=True)
class EgoSpeedConfig:
    """Wheel-speed-based ego velocity sensor parameters."""

    noise_std_mps: float = 0.08
    bias_mps: float = 0.0
    seed: int = 101

    def __post_init__(self) -> None:
        if self.noise_std_mps < 0.0:
            raise ValueError("noise_std_mps must be non-negative")


@dataclass(frozen=True)
class SensorOutput:
    """Sanitized perception message published by the Sensor ECU onto Virtual CAN."""

    timestamp_s: float
    ego_speed_est_mps: float
    target_detected: bool
    track_valid: bool
    track_stale: bool
    filtered_range_m: float | None
    filtered_range_rate_mps: float | None
    raw_range_m: float | None
    raw_range_rate_mps: float | None
    measurement_age_s: float
    radar_dropout_active: bool


class SensorECU:
    """Virtual Sensor ECU: radar + ego speed + 2-state Kalman tracker."""

    def __init__(
        self,
        radar_config: RadarConfig | None = None,
        kalman_config: KalmanConfig | None = None,
        ego_speed_config: EgoSpeedConfig | None = None,
        *,
        max_coast_age_s: float = 0.50,
    ) -> None:
        if max_coast_age_s <= 0.0:
            raise ValueError("max_coast_age_s must be positive")
        self.radar = RadarSensor(radar_config)
        self.kalman = KalmanFilter2D(kalman_config)
        self.ego_cfg = ego_speed_config if ego_speed_config is not None else EgoSpeedConfig()
        self.max_coast_age_s = float(max_coast_age_s)
        self._ego_rng = random.Random(self.ego_cfg.seed)
        self._last_meas_time_s: float | None = None

    def set_radar_faults(
        self,
        *,
        range_bias_m: float = 0.0,
        forced_dropout: bool = False,
    ) -> None:
        self.radar.set_faults(range_bias_m=range_bias_m, forced_dropout=forced_dropout)

    def reset(self) -> None:
        self.radar.reset()
        self.kalman.reset()
        self._ego_rng = random.Random(self.ego_cfg.seed)
        self._last_meas_time_s = None

    def _estimate_ego_speed(self, wheel_speeds_rad_s: tuple[float, ...], radius_m: float) -> float:
        mean_omega = sum(wheel_speeds_rad_s) / len(wheel_speeds_rad_s)
        raw_v = mean_omega * radius_m + self.ego_cfg.bias_mps
        if self.ego_cfg.noise_std_mps > 0.0:
            raw_v += self._ego_rng.gauss(0.0, self.ego_cfg.noise_std_mps)
        return max(0.0, raw_v)

    def step(
        self,
        time_s: float,
        dt_s: float,
        *,
        wheel_speeds_rad_s: tuple[float, float, float, float],
        wheel_radius_m: float,
        scene_range_m: float | None,
        scene_range_rate_mps: float | None,
    ) -> SensorOutput:
        """Advance perception by one ECU tick and return filtered output."""
        if dt_s <= 0.0:
            raise ValueError(f"dt_s must be positive, got {dt_s}")

        ego_v = self._estimate_ego_speed(wheel_speeds_rad_s, wheel_radius_m)

        if self.kalman.initialized:
            self.kalman.predict(dt_s)

        meas = self.radar.measure(time_s, scene_range_m, scene_range_rate_mps)
        target_in_scene = (
            scene_range_m is not None
            and self.radar.config.min_range_m <= scene_range_m <= self.radar.config.max_range_m
        )

        if meas is not None and meas.valid:
            est = self.kalman.update(meas.range_m, meas.range_rate_mps)
            self._last_meas_time_s = meas.capture_time_s
            raw_r = meas.range_m
            raw_rr = meas.range_rate_mps
            meas_age = max(0.0, time_s - meas.capture_time_s)
        else:
            est = self.kalman.estimate()
            raw_r = None
            raw_rr = None
            meas_age = (
                float("inf")
                if self._last_meas_time_s is None
                else max(0.0, time_s - self._last_meas_time_s)
            )

        track_stale = self.kalman.initialized and meas_age > self.max_coast_age_s
        track_valid = self.kalman.initialized and not track_stale
        dropout_active = target_in_scene and meas is None

        if track_valid:
            filt_r: float | None = max(0.0, est.range_m)
            filt_rr: float | None = est.range_rate_mps
        else:
            filt_r = None
            filt_rr = None

        return SensorOutput(
            timestamp_s=time_s,
            ego_speed_est_mps=ego_v,
            target_detected=meas is not None and meas.valid,
            track_valid=track_valid,
            track_stale=track_stale,
            filtered_range_m=filt_r,
            filtered_range_rate_mps=filt_rr,
            raw_range_m=raw_r,
            raw_range_rate_mps=raw_rr,
            measurement_age_s=meas_age,
            radar_dropout_active=dropout_active,
        )
