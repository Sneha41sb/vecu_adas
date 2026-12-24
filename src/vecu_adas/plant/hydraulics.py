"""Stage 2D brake hydraulics (first-order lag) and thermal brake fade.

Two physical effects are added on top of the Stage 2C wheel plant:

1. **Hydraulic actuator lag.** The commanded brake pressure does not arrive
   instantly at the caliper. A lumped hydraulic line behaves as a first-order
   low-pass system:

       tau_s * dp_actual/dt + p_actual = p_cmd

   with a typical passenger-car time constant ``tau_s`` of 0.05-0.15 s.
   ``first_order_pressure_step`` uses the exact zero-order-hold solution so the
   result is independent of step size.

2. **Thermal brake fade.** Braking dissipates power
   ``P = T_brake * |omega|`` [W] into the disc. A lumped disc heat capacity
   ``C_disc`` [J/K] and a convective cooling coefficient ``UA`` [W/K] give:

       C_disc * dT/dt = P - UA * (T - T_ambient)

   Above a fade onset temperature ``fade_onset_c`` the brake's friction
   coefficient (and therefore the brake torque produced per bar of pressure)
   decreases linearly until it reaches the ``max_fade_loss_fraction`` cap:

       fade_factor(T) = 1                      if T <= fade_onset
       fade_factor(T) = 1 - rate * (T - onset) otherwise (clipped at cap)

   Notes:
   - Fade acts on the **brake** (pad/rotor friction), not on the tyre-road
     friction coefficient. The tyre model's ``mu_peak`` is untouched.
   - No pad wear, no fluid boiling, no per-square-metre disc gradients are
     modelled: the disc is a single lumped thermal mass per wheel.
"""

from __future__ import annotations

import math
from dataclasses import dataclass


@dataclass(frozen=True)
class HydraulicsConfig:
    """Parameters for the hydraulic lag and lumped thermal brake model.

    Attributes:
        tau_s: Hydraulic pressure time constant [s] (default 0.10 s).
        brake_torque_per_bar_nm: Cold brake torque produced per bar of caliper
            pressure, per wheel [N*m/bar]. Default 25 N*m/bar, i.e. 80 bar
            gives 2000 N*m - typical for a small passenger-car caliper.
        fade_onset_c: Disc temperature where fade starts [deg C] (default 150).
        fade_rate_per_c: Fraction of brake torque lost per deg C above onset
            [1/deg C] (default 0.002).
        max_fade_loss_fraction: Cap on the fraction of torque lost (default 0.8,
            i.e. at most 80% loss).
        disc_heat_capacity_j_per_k: Lumped disc+caliper heat capacity [J/K]
            (default 2000 J/K ~ 2 kg steel/aluminium disc).
        cooling_coeff_w_per_k: Convective cooling coefficient UA [W/K]
            (default 8 W/K - conservative for a slowly moving car).
        T_ambient_c: Ambient temperature [deg C] (default 25).
    """

    tau_s: float = 0.10
    brake_torque_per_bar_nm: float = 25.0
    fade_onset_c: float = 150.0
    fade_rate_per_c: float = 0.002
    max_fade_loss_fraction: float = 0.80
    disc_heat_capacity_j_per_k: float = 2000.0
    cooling_coeff_w_per_k: float = 8.0
    T_ambient_c: float = 25.0

    def __post_init__(self) -> None:
        if self.tau_s <= 0.0:
            raise ValueError(f"tau_s must be positive, got {self.tau_s}")
        if self.brake_torque_per_bar_nm <= 0.0:
            raise ValueError(
                "brake_torque_per_bar_nm must be positive, got "
                f"{self.brake_torque_per_bar_nm}"
            )
        if not (0.0 <= self.fade_onset_c < 1000.0):
            raise ValueError(f"fade_onset_c out of range: {self.fade_onset_c}")
        if self.fade_rate_per_c <= 0.0:
            raise ValueError(f"fade_rate_per_c must be positive, got {self.fade_rate_per_c}")
        if not (0.0 <= self.max_fade_loss_fraction < 1.0):
            raise ValueError(
                "max_fade_loss_fraction must lie in [0, 1), got "
                f"{self.max_fade_loss_fraction}"
            )
        if self.disc_heat_capacity_j_per_k <= 0.0:
            raise ValueError(
                "disc_heat_capacity_j_per_k must be positive, got "
                f"{self.disc_heat_capacity_j_per_k}"
            )
        if self.cooling_coeff_w_per_k < 0.0:
            raise ValueError(
                f"cooling_coeff_w_per_k must be non-negative, got {self.cooling_coeff_w_per_k}"
            )
        if not (-273.15 < self.T_ambient_c < 1000.0):
            raise ValueError(f"T_ambient_c out of range: {self.T_ambient_c}")


@dataclass(frozen=True)
class WheelBrakeState:
    """Per-wheel hydraulic pressure and disc temperature state.

    Attributes:
        p_actual_bar: Actual caliper pressure [bar], >= 0.
        disc_temp_c: Lumped disc temperature [deg C].
    """

    p_actual_bar: float = 0.0
    disc_temp_c: float = 25.0


def first_order_pressure_step(
    p_actual_bar: float,
    p_cmd_bar: float,
    tau_s: float,
    dt_s: float,
) -> float:
    """Advance the first-order hydraulic lag exactly over ``dt_s`` (ZOH command).

    With ``p_cmd`` held constant over the step, the exact solution of
    ``tau_s * dp_actual/dt + p_actual = p_cmd`` is:

        p_next = p_actual + (p_cmd - p_actual) * (1 - exp(-dt_s / tau_s))
    """
    if dt_s <= 0.0:
        raise ValueError(f"dt_s must be positive, got {dt_s}")
    if tau_s <= 0.0:
        raise ValueError(f"tau_s must be positive, got {tau_s}")
    alpha = 1.0 - math.exp(-dt_s / tau_s)
    return p_actual_bar + (p_cmd_bar - p_actual_bar) * alpha


def fade_factor(disc_temp_c: float, config: HydraulicsConfig) -> float:
    """Return the brake-torque fade multiplier in [0, 1] for a disc temperature."""
    excess = disc_temp_c - config.fade_onset_c
    if excess <= 0.0:
        return 1.0
    loss = min(config.max_fade_loss_fraction, config.fade_rate_per_c * excess)
    return 1.0 - loss


def thermal_step(
    disc_temp_c: float,
    brake_power_w: float,
    config: HydraulicsConfig,
    dt_s: float,
) -> float:
    """Advance disc temperature exactly over ``dt_s`` for constant brake power.

    Solves ``C * dT/dt = P - UA * (T - T_ambient)`` with constant ``P``:

        T_inf  = T_ambient + P / UA
        T_next = T_inf + (T - T_inf) * exp(-UA * dt / C)

    When ``UA == 0`` (no cooling) the solution degenerates to
    ``T_next = T + P * dt / C``.
    """
    if dt_s <= 0.0:
        raise ValueError(f"dt_s must be positive, got {dt_s}")
    if brake_power_w < 0.0:
        raise ValueError(f"brake_power_w must be non-negative, got {brake_power_w}")

    ua = config.cooling_coeff_w_per_k
    c_th = config.disc_heat_capacity_j_per_k
    if ua == 0.0:
        return disc_temp_c + brake_power_w * dt_s / c_th
    t_inf = config.T_ambient_c + brake_power_w / ua
    return t_inf + (disc_temp_c - t_inf) * math.exp(-ua * dt_s / c_th)
