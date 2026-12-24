"""Lesson 14 validation metrics and real-time execution timing summaries."""

from __future__ import annotations

import math
from dataclasses import dataclass

from vecu_adas.sim import SimulationResult


@dataclass(frozen=True)
class TimingSummary:
    """Wall-clock execution statistics for one ECU task [microseconds]."""

    count: int
    mean_us: float
    p95_us: float
    max_us: float


@dataclass(frozen=True)
class ValidationMetrics:
    """Engineering KPIs extracted from a closed-loop SIL run."""

    scenario_name: str
    collision: bool
    min_range_m: float | None
    final_ego_speed_mps: float
    stopping_distance_m: float | None
    max_decel_mps2: float
    rms_speed_error_mps: float | None
    peak_disc_temp_c: float | None
    min_fade_factor: float | None
    abs_active_fraction: float
    locked_wheel_fraction: float
    aeb_triggered: bool
    degraded_triggered: bool
    radar_dropout_steps: int
    can_drop_rate: float
    can_avg_latency_ms: float
    can_utilization: float
    sensor_timing: TimingSummary
    adas_timing: TimingSummary
    actuation_timing: TimingSummary


def summarize_timing(samples_us: list[float]) -> TimingSummary:
    if not samples_us:
        return TimingSummary(count=0, mean_us=0.0, p95_us=0.0, max_us=0.0)
    ordered = sorted(samples_us)
    n = len(ordered)
    p95_idx = min(n - 1, int(math.floor(0.95 * (n - 1))))
    return TimingSummary(
        count=n,
        mean_us=sum(ordered) / n,
        p95_us=ordered[p95_idx],
        max_us=ordered[-1],
    )


def compute_validation_metrics(
    result: SimulationResult,
    *,
    acc_set_speed_mps: float | None = None,
) -> ValidationMetrics:
    logs = result.logs
    n = len(logs)
    ranges = [row.true_range_m for row in logs if row.true_range_m is not None]
    min_range = min(ranges) if ranges else None
    collision = min_range is not None and min_range <= 0.0

    max_decel = max((max(0.0, -row.ego_accel_mps2) for row in logs), default=0.0)
    temps = [row.max_disc_temp_c for row in logs if row.max_disc_temp_c is not None]
    fades = [row.min_fade_factor for row in logs if row.min_fade_factor is not None]

    stop_dist: float | None = None
    for row in logs:
        if row.ego_speed_mps <= 0.05:
            stop_dist = row.ego_pos_m
            break

    rms_err: float | None = None
    if acc_set_speed_mps is not None and n > 0:
        # Evaluate over second half of run to capture steady-state tracking.
        tail = logs[n // 2 :]
        rms_err = math.sqrt(
            sum((row.ego_speed_mps - acc_set_speed_mps) ** 2 for row in tail) / len(tail)
        )

    abs_frac = sum(1 for row in logs if row.abs_active) / n if n > 0 else 0.0
    lock_frac = sum(1 for row in logs if row.wheel_locked) / n if n > 0 else 0.0

    return ValidationMetrics(
        scenario_name=result.scenario_name,
        collision=collision,
        min_range_m=min_range,
        final_ego_speed_mps=logs[-1].ego_speed_mps if n > 0 else 0.0,
        stopping_distance_m=stop_dist,
        max_decel_mps2=max_decel,
        rms_speed_error_mps=rms_err,
        peak_disc_temp_c=max(temps) if temps else None,
        min_fade_factor=min(fades) if fades else None,
        abs_active_fraction=abs_frac,
        locked_wheel_fraction=lock_frac,
        aeb_triggered=any(row.aeb_active for row in logs),
        degraded_triggered=any(row.degraded_mode for row in logs),
        radar_dropout_steps=sum(1 for row in logs if row.radar_dropout_active),
        can_drop_rate=result.can_stats.drop_rate,
        can_avg_latency_ms=result.can_stats.avg_latency_s * 1000.0,
        can_utilization=result.can_stats.utilization_est,
        sensor_timing=summarize_timing(result.sensor_exec_us),
        adas_timing=summarize_timing(result.adas_exec_us),
        actuation_timing=summarize_timing(result.actuation_exec_us),
    )
