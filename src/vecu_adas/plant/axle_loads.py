"""Stage 2A static and dynamic axle normal-load transfer model."""

from __future__ import annotations

import math
from dataclasses import dataclass

from .parameters import VehicleParameters


@dataclass(frozen=True)
class AxleLoads:
    """Instantaneous front, rear, and four-wheel road normal forces [N].

    Sign conventions:
        - ``dynamic_transfer_n`` is positive when load transfers forward onto
          the front axle (i.e., during braking where ``accel_mps2 < 0``).
        - Wheel loads ``fl_n``, ``fr_n``, ``rl_n``, ``rr_n`` assume symmetric
          left/right lateral weight distribution.
    """

    front_axle_n: float
    rear_axle_n: float
    fl_n: float
    fr_n: float
    rl_n: float
    rr_n: float
    total_normal_n: float
    static_front_n: float
    static_rear_n: float
    dynamic_transfer_n: float
    rear_wheel_lifted: bool
    front_wheel_lifted: bool


def compute_axle_loads(
    params: VehicleParameters,
    road_grade_rad: float = 0.0,
    accel_mps2: float = 0.0,
) -> AxleLoads:
    """Compute front, rear, and 4-wheel normal loads [N] with pitch load transfer.

    Governing equations (quasi-static pitch equilibrium, uphill theta > 0):
        N_f = m*g*((l_r/L)*cos(theta) - (h_cg/L)*sin(theta)) - (m*h_cg/L)*a_x
        N_r = m*g*((l_f/L)*cos(theta) + (h_cg/L)*sin(theta)) + (m*h_cg/L)*a_x

    Physical non-negativity is enforced: if extreme deceleration or acceleration
    would lift an axle (N < 0), that axle is clamped to 0 N and the opposite axle
    carries the full road-normal weight ``m * g * cos(theta)``.
    """
    if not (-0.5 * math.pi < road_grade_rad < 0.5 * math.pi):
        raise ValueError(
            f"road_grade_rad must lie strictly in (-pi/2, pi/2), got {road_grade_rad}"
        )

    m = params.mass_kg
    g = params.gravity_mps2
    wheelbase = params.wheelbase_m
    h_cg = params.cg_height_m
    l_f = params.cg_to_front_axle_m
    l_r = params.cg_to_rear_axle_m

    total_normal = m * g * math.cos(road_grade_rad)
    grade_shift = m * g * (h_cg / wheelbase) * math.sin(road_grade_rad)

    static_front = total_normal * (l_r / wheelbase) - grade_shift
    static_rear = total_normal * (l_f / wheelbase) + grade_shift

    # Positive dynamic_transfer means forward shift onto front axle (a_x < 0).
    dynamic_transfer = -(m * h_cg / wheelbase) * float(accel_mps2)

    front_raw = static_front + dynamic_transfer
    rear_raw = static_rear - dynamic_transfer

    rear_lifted = rear_raw < 0.0
    front_lifted = front_raw < 0.0

    if rear_lifted:
        front_axle = total_normal
        rear_axle = 0.0
    elif front_lifted:
        front_axle = 0.0
        rear_axle = total_normal
    else:
        front_axle = front_raw
        rear_axle = rear_raw

    return AxleLoads(
        front_axle_n=front_axle,
        rear_axle_n=rear_axle,
        fl_n=0.5 * front_axle,
        fr_n=0.5 * front_axle,
        rl_n=0.5 * rear_axle,
        rr_n=0.5 * rear_axle,
        total_normal_n=total_normal,
        static_front_n=static_front,
        static_rear_n=static_rear,
        dynamic_transfer_n=dynamic_transfer,
        rear_wheel_lifted=rear_lifted,
        front_wheel_lifted=front_lifted,
    )
