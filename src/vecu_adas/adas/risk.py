"""Lesson 10 collision-risk estimation (TTC, stopping distance, required decel)."""

from __future__ import annotations

import math
from dataclasses import dataclass


@dataclass(frozen=True)
class RiskConfig:
    """Thresholds for AEB warning, partial braking, and full emergency braking."""

    ttc_warn_s: float = 2.6
    ttc_partial_s: float = 1.9
    ttc_full_s: float = 1.3
    a_req_warn_mps2: float = 3.2
    a_req_partial_mps2: float = 4.8
    a_req_full_mps2: float = 6.5
    standstill_margin_m: float = 2.0
    closing_eps_mps: float = 0.1

    def __post_init__(self) -> None:
        if not (0.0 < self.ttc_full_s < self.ttc_partial_s < self.ttc_warn_s):
            raise ValueError("Require 0 < ttc_full_s < ttc_partial_s < ttc_warn_s")
        if not (0.0 < self.a_req_warn_mps2 < self.a_req_partial_mps2 < self.a_req_full_mps2):
            raise ValueError(
                "Require 0 < a_req_warn_mps2 < a_req_partial_mps2 < a_req_full_mps2"
            )
        if self.standstill_margin_m < 0.0:
            raise ValueError("standstill_margin_m must be non-negative")


@dataclass(frozen=True)
class RiskEstimate:
    """Collision-risk metrics derived purely from sanitized Sensor ECU estimates."""

    closing_speed_mps: float
    ttc_s: float
    required_decel_mps2: float
    effective_gap_m: float
    warn: bool
    partial_brake: bool
    full_brake: bool


def estimate_collision_risk(
    range_m: float | None,
    range_rate_mps: float | None,
    ego_speed_mps: float,
    config: RiskConfig | None = None,
) -> RiskEstimate:
    """Evaluate longitudinal collision risk from filtered radar state."""
    cfg = config if config is not None else RiskConfig()
    if range_m is None or range_rate_mps is None or ego_speed_mps < 0.15:
        return RiskEstimate(
            closing_speed_mps=0.0,
            ttc_s=math.inf,
            required_decel_mps2=0.0,
            effective_gap_m=math.inf if range_m is None else max(0.0, range_m),
            warn=False,
            partial_brake=False,
            full_brake=False,
        )

    r = max(0.0, float(range_m))
    closing = max(0.0, -float(range_rate_mps))
    eff_gap = max(0.05, r - cfg.standstill_margin_m)

    if closing <= cfg.closing_eps_mps:
        return RiskEstimate(
            closing_speed_mps=closing,
            ttc_s=math.inf,
            required_decel_mps2=0.0,
            effective_gap_m=eff_gap,
            warn=False,
            partial_brake=False,
            full_brake=False,
        )

    ttc = r / closing
    req_decel = (closing * closing) / (2.0 * eff_gap)

    full = ttc <= cfg.ttc_full_s or req_decel >= cfg.a_req_full_mps2
    partial = full or ttc <= cfg.ttc_partial_s or req_decel >= cfg.a_req_partial_mps2
    warn = partial or ttc <= cfg.ttc_warn_s or req_decel >= cfg.a_req_warn_mps2

    return RiskEstimate(
        closing_speed_mps=closing,
        ttc_s=ttc,
        required_decel_mps2=req_decel,
        effective_gap_m=eff_gap,
        warn=warn,
        partial_brake=partial,
        full_brake=full,
    )
