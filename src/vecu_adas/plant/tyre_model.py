"""Stage 2B (Part 1) slip-based longitudinal tyre force and road surface models."""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Literal

TyreModelType = Literal["piecewise", "pacejka"]


@dataclass(frozen=True)
class RoadSurface:
    """Configurable tyre-road friction and Pacejka Magic Formula parameters.

    Attributes:
        name: Descriptive surface label (e.g. 'dry', 'wet', 'icy').
        mu_peak: Peak longitudinal friction coefficient at optimal slip [-].
        mu_slide: Sliding friction coefficient at 100% locked-wheel slip [-].
        optimal_slip: Magnitude of slip ratio where peak friction occurs [-].
        pacejka_b: Magic Formula stiffness factor B (for dimensionless slip) [-].
        pacejka_c: Magic Formula shape factor C [-].
        pacejka_e: Magic Formula curvature factor E (E <= 1.0) [-].
    """

    name: str
    mu_peak: float
    mu_slide: float
    optimal_slip: float
    pacejka_b: float
    pacejka_c: float
    pacejka_e: float

    def __post_init__(self) -> None:
        if self.mu_peak < 0.0:
            raise ValueError(f"mu_peak must be non-negative, got {self.mu_peak}")
        if not (0.0 <= self.mu_slide <= self.mu_peak):
            raise ValueError(
                f"mu_slide must satisfy 0 <= mu_slide <= mu_peak, got {self.mu_slide} vs {self.mu_peak}"
            )
        if not (0.0 < self.optimal_slip < 1.0):
            raise ValueError(
                f"optimal_slip must lie strictly in (0, 1), got {self.optimal_slip}"
            )
        if self.pacejka_b <= 0.0:
            raise ValueError(f"pacejka_b must be positive, got {self.pacejka_b}")
        if self.pacejka_c <= 0.0:
            raise ValueError(f"pacejka_c must be positive, got {self.pacejka_c}")
        if self.pacejka_e > 1.0:
            raise ValueError(f"pacejka_e must be <= 1.0, got {self.pacejka_e}")


SURFACE_PRESETS: dict[str, RoadSurface] = {
    "dry": RoadSurface(
        name="dry",
        mu_peak=0.95,
        mu_slide=0.78,
        optimal_slip=0.15,
        pacejka_b=11.0,
        pacejka_c=1.65,
        pacejka_e=0.25,
    ),
    "wet": RoadSurface(
        name="wet",
        mu_peak=0.60,
        mu_slide=0.45,
        optimal_slip=0.12,
        pacejka_b=13.5,
        pacejka_c=1.65,
        pacejka_e=0.35,
    ),
    "icy": RoadSurface(
        name="icy",
        mu_peak=0.20,
        mu_slide=0.14,
        optimal_slip=0.08,
        pacejka_b=20.0,
        pacejka_c=1.65,
        pacejka_e=0.45,
    ),
}


def get_surface_preset(name: str) -> RoadSurface:
    """Return a documented road surface preset ('dry', 'wet', or 'icy')."""
    key = name.strip().lower()
    if key not in SURFACE_PRESETS:
        raise ValueError(
            f"Unknown road surface preset '{name}'; available: {sorted(SURFACE_PRESETS)}"
        )
    return SURFACE_PRESETS[key]


@dataclass(frozen=True)
class FourWheelSurface:
    """Per-wheel road surface configuration supporting uniform and split-mu lanes."""

    fl: RoadSurface
    fr: RoadSurface
    rl: RoadSurface
    rr: RoadSurface

    @classmethod
    def uniform(cls, surface: str | RoadSurface) -> FourWheelSurface:
        """Apply the same road surface to all four wheels."""
        resolved = get_surface_preset(surface) if isinstance(surface, str) else surface
        return cls(fl=resolved, fr=resolved, rl=resolved, rr=resolved)

    @classmethod
    def split_mu(
        cls,
        left: str | RoadSurface = "dry",
        right: str | RoadSurface = "icy",
    ) -> FourWheelSurface:
        """Assign independent left-track and right-track road surfaces."""
        left_s = get_surface_preset(left) if isinstance(left, str) else left
        right_s = get_surface_preset(right) if isinstance(right, str) else right
        return cls(fl=left_s, fr=right_s, rl=left_s, rr=right_s)


@dataclass(frozen=True)
class TyreForceResult:
    """Longitudinal tyre force and saturation state for one wheel."""

    slip_ratio: float
    braking_slip_magnitude: float
    longitudinal_force_n: float
    effective_mu: float
    peak_possible_force_n: float
    is_saturated: bool
    is_post_peak_sliding: bool


def compute_longitudinal_slip(
    vehicle_speed_mps: float,
    wheel_angular_speed_rad_s: float,
    wheel_radius_m: float,
    v_eps_mps: float = 0.5,
) -> float:
    """Compute unified longitudinal slip ratio lambda in [-1.0, 1.0].

    Convention:
        lambda = (omega * R_eff - v_x) / max(|v_x|, |omega * R_eff|, v_eps)
        - lambda == 0.0 : free rolling (omega * R_eff == v_x)
        - lambda < 0.0  : braking (-1.0 indicates a locked wheel omega == 0)
        - lambda > 0.0  : driving traction (+1.0 indicates wheelspin from rest)
    """
    if wheel_radius_m <= 0.0:
        raise ValueError(f"wheel_radius_m must be positive, got {wheel_radius_m}")
    if v_eps_mps <= 0.0:
        raise ValueError(f"v_eps_mps must be positive, got {v_eps_mps}")

    wheel_linear_speed = float(wheel_angular_speed_rad_s) * float(wheel_radius_m)
    vx = float(vehicle_speed_mps)
    denom = max(abs(vx), abs(wheel_linear_speed), float(v_eps_mps))
    slip = (wheel_linear_speed - vx) / denom
    return max(-1.0, min(1.0, slip))


def compute_tyre_force(
    slip_ratio: float,
    normal_load_n: float,
    surface: RoadSurface,
    model: TyreModelType = "piecewise",
) -> TyreForceResult:
    """Compute slip-dependent longitudinal tyre force F_x [N] for one wheel.

    Args:
        slip_ratio: Unified signed slip ratio lambda in [-1.0, 1.0].
        normal_load_n: Instantaneous wheel normal force F_z >= 0 [N].
        surface: Road friction and curve parameters.
        model: 'piecewise' (default linear rise + linear post-peak drop) or
            'pacejka' (pure longitudinal Magic Formula).
    """
    if not (-1.0 <= slip_ratio <= 1.0):
        raise ValueError(f"slip_ratio must lie in [-1.0, 1.0], got {slip_ratio}")
    if normal_load_n < 0.0:
        raise ValueError(f"normal_load_n must be non-negative, got {normal_load_n}")
    if model not in ("piecewise", "pacejka"):
        raise ValueError(f"Unsupported tyre model '{model}'; expected 'piecewise' or 'pacejka'")

    lam = float(slip_ratio)
    fz = float(normal_load_n)
    abs_slip = abs(lam)
    peak_possible = surface.mu_peak * fz
    braking_mag = max(0.0, -lam)

    if fz == 0.0 or lam == 0.0:
        return TyreForceResult(
            slip_ratio=lam,
            braking_slip_magnitude=braking_mag,
            longitudinal_force_n=0.0,
            effective_mu=0.0,
            peak_possible_force_n=peak_possible,
            is_saturated=abs_slip >= surface.optimal_slip,
            is_post_peak_sliding=abs_slip > surface.optimal_slip,
        )

    sign = 1.0 if lam > 0.0 else -1.0

    if model == "piecewise":
        if abs_slip <= surface.optimal_slip:
            eff_mu = surface.mu_peak * (abs_slip / surface.optimal_slip)
        else:
            slip_excess = abs_slip - surface.optimal_slip
            slip_span = 1.0 - surface.optimal_slip
            eff_mu = surface.mu_peak - (surface.mu_peak - surface.mu_slide) * (
                slip_excess / slip_span
            )
    else:
        b = surface.pacejka_b
        c = surface.pacejka_c
        e = surface.pacejka_e
        bx = b * abs_slip
        inner = bx - e * (bx - math.atan(bx))
        eff_mu = surface.mu_peak * math.sin(c * math.atan(inner))

    force_n = sign * eff_mu * fz
    return TyreForceResult(
        slip_ratio=lam,
        braking_slip_magnitude=braking_mag,
        longitudinal_force_n=force_n,
        effective_mu=eff_mu,
        peak_possible_force_n=peak_possible,
        is_saturated=abs_slip >= surface.optimal_slip,
        is_post_peak_sliding=abs_slip > surface.optimal_slip,
    )
