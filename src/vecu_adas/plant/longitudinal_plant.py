"""Phase 1 physics-based 1-DOF longitudinal vehicle dynamics plant."""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Literal

from .axle_loads import AxleLoads, compute_axle_loads
from .parameters import VehicleParameters

IntegratorName = Literal["rk4", "euler"]


@dataclass(frozen=True)
class ForceBreakdown:
    """Instantaneous longitudinal force balance components [N].

    Sign convention follows the road-aligned coordinate frame (+s forward):
    ``net_force_n = tractive_force_n - brake_force_n - aero_drag_n - rolling_resistance_n - grade_force_n``
    where ``grade_force_n = m * g * sin(theta)`` (positive uphill).
    """

    tractive_force_n: float
    brake_force_n: float
    aero_drag_n: float
    rolling_resistance_n: float
    grade_force_n: float
    net_force_n: float


@dataclass(frozen=True)
class PlantState:
    """Longitudinal kinematic state of the vehicle plant."""

    time_s: float
    position_m: float
    velocity_mps: float
    acceleration_mps2: float


@dataclass(frozen=True)
class PlantStepResult:
    """Diagnostic output returned from one plant integration step."""

    state: PlantState
    forces: ForceBreakdown
    stopped_within_step: bool


class LongitudinalVehiclePlant:
    """1-DOF longitudinal vehicle dynamics plant (Phase 1).

    Governing ODE for forward motion (v > 0):
        m * dv/dt = F_tractive - F_brake - F_drag - F_rolling - m * g * sin(theta)
        ds/dt     = v

    Where:
        F_drag    = 0.5 * rho * Cd * A * v^2
        F_rolling = Crr * m * g * cos(theta)

    Phase 1 scope intentionally excludes tyre-road friction saturation limits
    and actuator dynamics (added in Phase 2), treating ``tractive_force_n`` and
    ``brake_force_n`` as ideal longitudinal tyre-road forces limited only by
    non-negative forward velocity clamping (brakes cannot drive the car backward).
    """

    def __init__(
        self,
        params: VehicleParameters | None = None,
        *,
        initial_position_m: float = 0.0,
        initial_velocity_mps: float = 0.0,
        integrator: IntegratorName = "rk4",
    ) -> None:
        if initial_velocity_mps < 0.0:
            raise ValueError(
                f"initial_velocity_mps must be non-negative in Phase 1, got {initial_velocity_mps}"
            )
        if integrator not in ("rk4", "euler"):
            raise ValueError(f"Unsupported integrator '{integrator}'; expected 'rk4' or 'euler'")

        self.params = params if params is not None else VehicleParameters()
        self.integrator: IntegratorName = integrator
        self._state = PlantState(
            time_s=0.0,
            position_m=float(initial_position_m),
            velocity_mps=float(initial_velocity_mps),
            acceleration_mps2=0.0,
        )

    @property
    def state(self) -> PlantState:
        """Return the current plant kinematic state."""
        return self._state

    def compute_axle_loads(self, road_grade_rad: float = 0.0) -> AxleLoads:
        """Evaluate front, rear, and 4-wheel normal loads at current acceleration."""
        return compute_axle_loads(
            params=self.params,
            road_grade_rad=road_grade_rad,
            accel_mps2=self._state.acceleration_mps2,
        )

    @staticmethod
    def _validate_inputs(
        tractive_force_n: float,
        brake_force_n: float,
        road_grade_rad: float,
    ) -> None:
        if tractive_force_n < 0.0:
            raise ValueError(f"tractive_force_n must be non-negative, got {tractive_force_n}")
        if brake_force_n < 0.0:
            raise ValueError(f"brake_force_n must be non-negative, got {brake_force_n}")
        if not (-0.5 * math.pi < road_grade_rad < 0.5 * math.pi):
            raise ValueError(
                f"road_grade_rad must lie strictly in (-pi/2, pi/2), got {road_grade_rad}"
            )

    def compute_forces(
        self,
        velocity_mps: float,
        tractive_force_n: float = 0.0,
        brake_force_n: float = 0.0,
        road_grade_rad: float = 0.0,
    ) -> ForceBreakdown:
        """Evaluate longitudinal forces [N] at the given speed and inputs."""
        self._validate_inputs(tractive_force_n, brake_force_n, road_grade_rad)

        v = max(0.0, float(velocity_mps))
        m = self.params.mass_kg
        g = self.params.gravity_mps2

        grade_force = m * g * math.sin(road_grade_rad)
        rolling_max = self.params.rolling_resistance_coeff * m * g * math.cos(road_grade_rad)

        if v > 0.0:
            aero_drag = self.params.aero_drag_factor * (v * v)
            rolling = rolling_max
            net_force = tractive_force_n - brake_force_n - aero_drag - rolling - grade_force
        else:
            # At standstill, rolling resistance and brakes resist breakaway rather
            # than pushing the vehicle backward.
            aero_drag = 0.0
            drive_minus_grade = tractive_force_n - grade_force
            hold_capacity = brake_force_n + rolling_max
            if drive_minus_grade > hold_capacity:
                rolling = rolling_max
                net_force = drive_minus_grade - hold_capacity
            else:
                rolling = max(0.0, min(rolling_max, drive_minus_grade))
                net_force = 0.0

        return ForceBreakdown(
            tractive_force_n=float(tractive_force_n),
            brake_force_n=float(brake_force_n),
            aero_drag_n=aero_drag,
            rolling_resistance_n=rolling,
            grade_force_n=grade_force,
            net_force_n=net_force,
        )

    def compute_acceleration(
        self,
        velocity_mps: float,
        tractive_force_n: float = 0.0,
        brake_force_n: float = 0.0,
        road_grade_rad: float = 0.0,
    ) -> float:
        """Return longitudinal acceleration dv/dt [m/s^2] at the given state."""
        forces = self.compute_forces(
            velocity_mps=velocity_mps,
            tractive_force_n=tractive_force_n,
            brake_force_n=brake_force_n,
            road_grade_rad=road_grade_rad,
        )
        return forces.net_force_n / self.params.mass_kg

    def _free_motion_acceleration(
        self,
        velocity_mps: float,
        tractive_force_n: float,
        brake_force_n: float,
        road_grade_rad: float,
    ) -> float:
        """Unclamped forward-branch ODE acceleration used inside RK4 sub-stages."""
        m = self.params.mass_kg
        g = self.params.gravity_mps2
        v = max(0.0, velocity_mps)
        aero_drag = self.params.aero_drag_factor * (v * v)
        rolling = self.params.rolling_resistance_coeff * m * g * math.cos(road_grade_rad)
        grade_force = m * g * math.sin(road_grade_rad)
        net_force = tractive_force_n - brake_force_n - aero_drag - rolling - grade_force
        return net_force / m

    def _integrate_substep(
        self,
        pos_m: float,
        vel_mps: float,
        dt_s: float,
        tractive_force_n: float,
        brake_force_n: float,
        road_grade_rad: float,
    ) -> tuple[float, float]:
        """Advance (position, velocity) over dt_s using the configured integrator."""
        if self.integrator == "euler":
            acc = self._free_motion_acceleration(
                vel_mps, tractive_force_n, brake_force_n, road_grade_rad
            )
            return pos_m + vel_mps * dt_s, vel_mps + acc * dt_s

        # Classical 4th-order Runge-Kutta (RK4) for coupled (s, v) system
        k1_s = vel_mps
        k1_v = self._free_motion_acceleration(
            vel_mps, tractive_force_n, brake_force_n, road_grade_rad
        )

        v2 = vel_mps + 0.5 * dt_s * k1_v
        k2_s = v2
        k2_v = self._free_motion_acceleration(
            v2, tractive_force_n, brake_force_n, road_grade_rad
        )

        v3 = vel_mps + 0.5 * dt_s * k2_v
        k3_s = v3
        k3_v = self._free_motion_acceleration(
            v3, tractive_force_n, brake_force_n, road_grade_rad
        )

        v4 = vel_mps + dt_s * k3_v
        k4_s = v4
        k4_v = self._free_motion_acceleration(
            v4, tractive_force_n, brake_force_n, road_grade_rad
        )

        next_pos = pos_m + (dt_s / 6.0) * (k1_s + 2.0 * k2_s + 2.0 * k3_s + k4_s)
        next_vel = vel_mps + (dt_s / 6.0) * (k1_v + 2.0 * k2_v + 2.0 * k3_v + k4_v)
        return next_pos, next_vel

    def _find_stop_substep(
        self,
        pos_m: float,
        vel_mps: float,
        dt_s: float,
        tractive_force_n: float,
        brake_force_n: float,
        road_grade_rad: float,
    ) -> float:
        """Locate the exact position where velocity reaches zero within (0, dt_s]."""
        lo = 0.0
        hi = dt_s
        for _ in range(48):
            mid = 0.5 * (lo + hi)
            _, v_mid = self._integrate_substep(
                pos_m, vel_mps, mid, tractive_force_n, brake_force_n, road_grade_rad
            )
            if v_mid > 0.0:
                lo = mid
            else:
                hi = mid
        stop_pos, _ = self._integrate_substep(
            pos_m, vel_mps, lo, tractive_force_n, brake_force_n, road_grade_rad
        )
        return stop_pos

    def step(
        self,
        dt_s: float,
        tractive_force_n: float = 0.0,
        brake_force_n: float = 0.0,
        road_grade_rad: float = 0.0,
    ) -> PlantStepResult:
        """Advance the vehicle plant forward by ``dt_s`` seconds."""
        if dt_s <= 0.0:
            raise ValueError(f"dt_s must be positive, got {dt_s}")
        self._validate_inputs(tractive_force_n, brake_force_n, road_grade_rad)

        pos = self._state.position_m
        vel = self._state.velocity_mps
        next_time = self._state.time_s + dt_s
        stopped_within_step = False

        if vel == 0.0:
            forces = self.compute_forces(
                0.0, tractive_force_n, brake_force_n, road_grade_rad
            )
            if forces.net_force_n <= 0.0:
                next_pos = pos
                next_vel = 0.0
            else:
                next_pos, next_vel = self._integrate_substep(
                    pos, 0.0, dt_s, tractive_force_n, brake_force_n, road_grade_rad
                )
        else:
            next_pos, next_vel = self._integrate_substep(
                pos, vel, dt_s, tractive_force_n, brake_force_n, road_grade_rad
            )
            if next_vel <= 0.0:
                next_pos = self._find_stop_substep(
                    pos, vel, dt_s, tractive_force_n, brake_force_n, road_grade_rad
                )
                next_vel = 0.0
                stopped_within_step = True

        end_forces = self.compute_forces(
            next_vel, tractive_force_n, brake_force_n, road_grade_rad
        )
        end_acc = end_forces.net_force_n / self.params.mass_kg
        self._state = PlantState(
            time_s=next_time,
            position_m=next_pos,
            velocity_mps=next_vel,
            acceleration_mps2=end_acc,
        )
        return PlantStepResult(
            state=self._state,
            forces=end_forces,
            stopped_within_step=stopped_within_step,
        )
