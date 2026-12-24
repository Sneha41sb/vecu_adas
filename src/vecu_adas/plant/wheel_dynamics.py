"""Stage 2C four-wheel rotational dynamics with slip-coupled tyre forces and ABS.

This module upgrades the Phase 1 point-mass plant to a wheel-level model:
each of the four wheels carries its own angular speed state, its own slip
ratio, its own normal load, and its own road surface (uniform or split-mu).
An optional per-wheel ABS controller (see ``abs_brakes``) modulates the
applied brake torque to keep the wheel away from lock-up.

Wheel rotational equation (omega > 0 is the forward-rolling direction):

    I_w * domega/dt = T_drive - T_brake - F_x * R - T_rr

The road-force torque enters with a NEGATIVE sign: a forward road force at
the contact patch drags the tread and decelerates the wheel's forward
rotation (traction case), while a backward (braking) road force spins the
wheel forward against the brake. Rolling resistance acts as a wheel torque
``T_rr = Crr * F_z * R`` opposing rotation (not as a body force like Phase 1);
in free-rolling coastdown this reproduces Phase 1's ``a = -Crr * g`` exactly.

Vehicle longitudinal equation (road-aligned frame, uphill theta > 0):

    m * dv/dt = sum_i F_x,i - F_drag - m * g * sin(theta)
    ds/dt     = v

with ``F_drag = 0.5 * rho * Cd * A * v^2``. The (v, omega_fl, omega_fr,
omega_rl, omega_rr) system is integrated with classical RK4; normal loads
(from quasi-static axle load transfer) and ABS commands are frozen at the
plant step rate, mirroring discrete ECU behaviour.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Literal, Sequence

from .abs_brakes import AbsConfig, AbsPhase, AbsWheelController
from .axle_loads import compute_axle_loads
from .hydraulics import (
    HydraulicsConfig,
    WheelBrakeState,
    fade_factor,
    first_order_pressure_step,
    thermal_step,
)
from .parameters import VehicleParameters
from .tyre_model import FourWheelSurface, compute_longitudinal_slip, compute_tyre_force

CornerName = Literal["fl", "fr", "rl", "rr"]
CORNERS: tuple[str, ...] = ("fl", "fr", "rl", "rr")


@dataclass(frozen=True)
class WheelParams:
    """Per-wheel rotational parameters (SI units).

    Attributes:
        moment_of_inertia_kg_m2: Wheel + tyre + rotor rotational inertia [kg*m^2].
        radius_m: Effective rolling radius R_eff [m].
        slip_eps_mps: Low-speed slip regularisation speed v_eps [m/s].
    """

    moment_of_inertia_kg_m2: float = 1.8
    radius_m: float = 0.32
    slip_eps_mps: float = 0.5

    def __post_init__(self) -> None:
        if self.moment_of_inertia_kg_m2 <= 0.0:
            raise ValueError(
                f"moment_of_inertia_kg_m2 must be positive, got {self.moment_of_inertia_kg_m2}"
            )
        if self.radius_m <= 0.0:
            raise ValueError(f"radius_m must be positive, got {self.radius_m}")
        if self.slip_eps_mps <= 0.0:
            raise ValueError(f"slip_eps_mps must be positive, got {self.slip_eps_mps}")


@dataclass(frozen=True)
class FourWheel:
    """Per-corner scalar container (front-left, front-right, rear-left, rear-right)."""

    fl: float
    fr: float
    rl: float
    rr: float

    @classmethod
    def zeros(cls) -> "FourWheel":
        return cls(0.0, 0.0, 0.0, 0.0)

    @classmethod
    def uniform(cls, value: float) -> "FourWheel":
        return cls(value, value, value, value)

    def __iter__(self):
        yield self.fl
        yield self.fr
        yield self.rl
        yield self.rr

    def __getitem__(self, corner: str) -> float:
        if corner not in CORNERS:
            raise KeyError(f"Unknown wheel corner '{corner}'; expected one of {CORNERS}")
        return getattr(self, corner)


def _validate_torques(torques: FourWheel, name: str) -> None:
    for corner in CORNERS:
        value = torques[corner]
        if value < 0.0:
            raise ValueError(f"{name}[{corner}] must be non-negative, got {value}")


def brake_demand_from_total(total_brake_torque_nm: float, front_bias: float = 0.65) -> FourWheel:
    """Split a total brake torque demand [N*m] over four wheels with a front bias."""
    if total_brake_torque_nm < 0.0:
        raise ValueError(
            f"total_brake_torque_nm must be non-negative, got {total_brake_torque_nm}"
        )
    if not (0.0 <= front_bias <= 1.0):
        raise ValueError(f"front_bias must lie in [0, 1], got {front_bias}")
    front_each = 0.5 * front_bias * total_brake_torque_nm
    rear_each = 0.5 * (1.0 - front_bias) * total_brake_torque_nm
    return FourWheel(front_each, front_each, rear_each, rear_each)


@dataclass(frozen=True)
class WheelPlantState:
    """Longitudinal kinematic state of the four-wheel plant."""

    time_s: float
    position_m: float
    velocity_mps: float
    wheel_omega_rad_s: FourWheel


@dataclass(frozen=True)
class WheelPlantStepResult:
    """Diagnostic output from one four-wheel plant integration step.

    All per-wheel quantities are evaluated at the END of the step.
    ``abs_phase`` is ``None`` when the plant runs without ABS (torque demand
    is then passed straight through to the wheels).
    """

    state: WheelPlantState
    slip_ratio: FourWheel
    normal_load_n: FourWheel
    tyre_force_n: FourWheel
    applied_brake_torque_nm: FourWheel
    abs_phase: dict[str, str] | None
    locked_wheel: FourWheel
    stopped_within_step: bool
    hydraulic_pressure_bar: FourWheel | None = None
    disc_temperature_c: FourWheel | None = None
    fade_factor: FourWheel | None = None


class FourWheelVehiclePlant:
    """Wheel-level 1-DOF longitudinal plant with tyre forces and optional ABS.

    Governing ODEs (see module docstring): vehicle speed couples to wheel
    speeds only through the slip-dependent tyre forces ``F_x(lambda, Fz)``,
    exactly as in the real car. Phase 1's rolling-resistance body force moves
    into the wheel torque balance here.
    """

    def __init__(
        self,
        params: VehicleParameters | None = None,
        wheel_params: WheelParams | None = None,
        surfaces: FourWheelSurface | None = None,
        abs_config: AbsConfig | None = None,
        hydraulics_config: HydraulicsConfig | None = None,
        *,
        initial_velocity_mps: float = 0.0,
    ) -> None:
        self.params = params if params is not None else VehicleParameters()
        self.wheel_params = wheel_params if wheel_params is not None else WheelParams()
        self.surfaces = surfaces if surfaces is not None else FourWheelSurface.uniform("dry")
        self.abs_config = abs_config
        self._abs: dict[str, AbsWheelController] | None = (
            {c: AbsWheelController(abs_config) for c in CORNERS} if abs_config is not None else None
        )
        self.hydraulics_config = hydraulics_config
        self._brake_state: dict[str, WheelBrakeState] | None = (
            {c: WheelBrakeState(disc_temp_c=hydraulics_config.T_ambient_c) for c in CORNERS}
            if hydraulics_config is not None
            else None
        )

        if initial_velocity_mps < 0.0:
            raise ValueError(
                f"initial_velocity_mps must be non-negative, got {initial_velocity_mps}"
            )
        v0 = float(initial_velocity_mps)
        self._state = WheelPlantState(
            time_s=0.0,
            position_m=0.0,
            velocity_mps=v0,
            wheel_omega_rad_s=FourWheel.uniform(v0 / self.wheel_params.radius_m),
        )
        self._accel_mps2 = 0.0

    @property
    def state(self) -> WheelPlantState:
        """Return the current plant state."""
        return self._state

    def compute_wheel_loads(self, road_grade_rad: float = 0.0) -> FourWheel:
        """Evaluate per-wheel normal forces Fz [N] at the current acceleration."""
        loads = compute_axle_loads(
            params=self.params, road_grade_rad=road_grade_rad, accel_mps2=self._accel_mps2
        )
        return FourWheel(fl=loads.fl_n, fr=loads.fr_n, rl=loads.rl_n, rr=loads.rr_n)

    # ------------------------------------------------------------------
    # Physics helpers
    # ------------------------------------------------------------------

    def _slip(self, vehicle_speed_mps: float, omega_rad_s: float) -> float:
        return compute_longitudinal_slip(
            vehicle_speed_mps=vehicle_speed_mps,
            wheel_angular_speed_rad_s=omega_rad_s,
            wheel_radius_m=self.wheel_params.radius_m,
            v_eps_mps=self.wheel_params.slip_eps_mps,
        )

    def _tyre_force(
        self, corner: str, vehicle_speed_mps: float, omega_rad_s: float, fz_n: float
    ) -> float:
        lam = self._slip(vehicle_speed_mps, omega_rad_s)
        surface = getattr(self.surfaces, corner)
        return compute_tyre_force(lam, fz_n, surface).longitudinal_force_n

    def _derivs(
        self,
        velocity_mps: float,
        omegas: Sequence[float],
        drive: FourWheel,
        brake: FourWheel,
        loads: FourWheel,
        road_grade_rad: float,
    ) -> tuple[float, list[float]]:
        """Return (dv/dt, [domega_i/dt]) for the coupled 5-state system."""
        v = max(0.0, float(velocity_mps))
        r = self.wheel_params.radius_m
        inertia = self.wheel_params.moment_of_inertia_kg_m2
        crr = self.params.rolling_resistance_coeff

        fx = [
            self._tyre_force(c, v, w, loads[c]) for c, w in zip(CORNERS, omegas)
        ]
        drag = self.params.aero_drag_factor * v * v
        dvdt = (
            sum(fx) - drag
        ) / self.params.mass_kg - self.params.gravity_mps2 * math.sin(road_grade_rad)

        dwdt: list[float] = []
        for corner, omega, f in zip(CORNERS, omegas, fx):
            spin = 1.0 if omega > 0.0 else (-1.0 if omega < 0.0 else 0.0)
            t_rr = crr * loads[corner] * r * spin  # rolling resistance moment [N*m]
            dwdt.append(
                (drive[corner] - brake[corner] - f * r - t_rr) / inertia
            )
        return dvdt, dwdt

    def _advance(
        self,
        velocity_mps: float,
        omegas: Sequence[float],
        dt_s: float,
        drive: FourWheel,
        brake: FourWheel,
        loads: FourWheel,
        road_grade_rad: float,
    ) -> tuple[float, list[float]]:
        """One classical RK4 step of the coupled (v, omega) system."""
        a1, w1 = self._derivs(velocity_mps, omegas, drive, brake, loads, road_grade_rad)

        v2 = velocity_mps + 0.5 * dt_s * a1
        om2 = [w + 0.5 * dt_s * d for w, d in zip(omegas, w1)]
        a2, w2 = self._derivs(v2, om2, drive, brake, loads, road_grade_rad)

        v3 = velocity_mps + 0.5 * dt_s * a2
        om3 = [w + 0.5 * dt_s * d for w, d in zip(omegas, w2)]
        a3, w3 = self._derivs(v3, om3, drive, brake, loads, road_grade_rad)

        v4 = velocity_mps + dt_s * a3
        om4 = [w + dt_s * d for w, d in zip(omegas, w3)]
        a4, w4 = self._derivs(v4, om4, drive, brake, loads, road_grade_rad)

        next_v = velocity_mps + (dt_s / 6.0) * (a1 + 2.0 * a2 + 2.0 * a3 + a4)
        next_w = [
            w + (dt_s / 6.0) * (d1 + 2.0 * d2 + 2.0 * d3 + d4)
            for w, d1, d2, d3, d4 in zip(omegas, w1, w2, w3, w4)
        ]
        return next_v, next_w

    # ------------------------------------------------------------------
    # Public stepping API
    # ------------------------------------------------------------------

    def step(
        self,
        dt_s: float,
        brake_torque_demand_nm: FourWheel | None = None,
        drive_torque_nm: FourWheel | None = None,
        road_grade_rad: float = 0.0,
    ) -> WheelPlantStepResult:
        """Advance the four-wheel plant by ``dt_s`` seconds.

        Args:
            dt_s: Integration step [s] (> 0). Also the ABS control period.
            brake_torque_demand_nm: Per-wheel brake torque demand [N*m] (>= 0).
            drive_torque_nm: Per-wheel drive torque [N*m] (>= 0).
            road_grade_rad: Road grade angle [rad], uphill positive.
        """
        if dt_s <= 0.0:
            raise ValueError(f"dt_s must be positive, got {dt_s}")
        if not (-0.5 * math.pi < road_grade_rad < 0.5 * math.pi):
            raise ValueError(
                f"road_grade_rad must lie strictly in (-pi/2, pi/2), got {road_grade_rad}"
            )
        brake = brake_torque_demand_nm if brake_torque_demand_nm is not None else FourWheel.zeros()
        drive = drive_torque_nm if drive_torque_nm is not None else FourWheel.zeros()
        _validate_torques(brake, "brake_torque_demand_nm")
        _validate_torques(drive, "drive_torque_nm")

        pos = self._state.position_m
        v = self._state.velocity_mps
        omegas = list(self._state.wheel_omega_rad_s)
        loads = self.compute_wheel_loads(road_grade_rad)

        # --- ABS update at the plant step rate (discrete ECU behaviour) ---
        abs_phase: dict[str, str] | None = None
        if self._abs is not None:
            applied: dict[str, float] = {}
            abs_phase = {}
            for i, corner in enumerate(CORNERS):
                lam = self._slip(max(0.0, v), omegas[i])
                cmd, phase = self._abs[corner].step(brake[corner], lam, dt_s)
                applied[corner] = cmd
                abs_phase[corner] = phase
            applied_brake = FourWheel(
                applied["fl"], applied["fr"], applied["rl"], applied["rr"]
            )
        else:
            applied_brake = brake

        # --- Hydraulic lag + thermal fade (Stage 2D) ---
        hydraulic_pressure_bar: FourWheel | None = None
        disc_temperature_c: FourWheel | None = None
        fade: FourWheel | None = None
        if self._brake_state is not None:
            k = self.hydraulics_config.brake_torque_per_bar_nm
            pressures: dict[str, float] = {}
            temps: dict[str, float] = {}
            fades: dict[str, float] = {}
            effective: dict[str, float] = {}
            for i, corner in enumerate(CORNERS):
                state = self._brake_state[corner]
                p_cmd_bar = applied_brake[corner] / k
                p_next_bar = first_order_pressure_step(
                    state.p_actual_bar, p_cmd_bar,
                    self.hydraulics_config.tau_s, dt_s,
                )
                fade_f = fade_factor(state.disc_temp_c, self.hydraulics_config)
                brake_torque_eff_nm = p_next_bar * k * fade_f
                # Brake power into the disc: torque opposing wheel rotation.
                omega_abs = abs(omegas[i])
                p_w = brake_torque_eff_nm * omega_abs
                t_next_c = thermal_step(
                    state.disc_temp_c, p_w,
                    self.hydraulics_config, dt_s,
                )
                self._brake_state[corner] = WheelBrakeState(
                    p_actual_bar=p_next_bar,
                    disc_temp_c=t_next_c,
                )
                pressures[corner] = p_next_bar
                temps[corner] = t_next_c
                fades[corner] = fade_f
                effective[corner] = brake_torque_eff_nm
            applied_brake_eff = FourWheel(
                effective["fl"], effective["fr"], effective["rl"], effective["rr"]
            )
            hydraulic_pressure_bar = FourWheel(*(pressures[c] for c in CORNERS))
            disc_temperature_c = FourWheel(*(temps[c] for c in CORNERS))
            fade = FourWheel(*(fades[c] for c in CORNERS))
        else:
            applied_brake_eff = applied_brake

        # --- Stationary hold: standstill with no drive torque stays put ---
        stationary = v == 0.0 and all(w == 0.0 for w in omegas)
        stopped_within_step = False
        if stationary and all(drive[c] == 0.0 for c in CORNERS):
            next_pos, next_v, next_ws = pos, 0.0, [0.0] * 4
        else:
            next_v, next_ws = self._advance(
                v, omegas, dt_s, drive, applied_brake_eff, loads, road_grade_rad
            )
            if v > 0.0 and next_v <= 0.0:
                # Locate the stop instant by bisection, then clamp.
                lo, hi = 0.0, dt_s
                for _ in range(40):
                    mid = 0.5 * (lo + hi)
                    v_mid, _ = self._advance(
                        v, omegas, mid, drive, applied_brake_eff, loads, road_grade_rad
                    )
                    if v_mid > 0.0:
                        lo = mid
                    else:
                        hi = mid
                v_end, _ = self._advance(
                    v, omegas, lo, drive, applied_brake_eff, loads, road_grade_rad
                )
                next_pos = pos + 0.5 * (v + max(0.0, v_end)) * lo
                next_v, next_ws = 0.0, [0.0] * 4
                stopped_within_step = True
            else:
                next_pos = pos + 0.5 * (v + max(0.0, next_v)) * dt_s

            # Physical clamps: no reverse rotation, no reverse vehicle motion.
            next_ws = [max(0.0, w) for w in next_ws]
            next_v = max(0.0, next_v)

        # --- End-of-step diagnostics and acceleration update -------------
        end_v = max(0.0, next_v)
        end_slip = FourWheel(*[self._slip(end_v, w) for w in next_ws])
        end_fx = FourWheel(
            *[self._tyre_force(c, end_v, w, loads[c]) for c, w in zip(CORNERS, next_ws)]
        )
        drag = self.params.aero_drag_factor * end_v * end_v
        self._accel_mps2 = (sum(end_fx) - drag) / self.params.mass_kg - (
            self.params.gravity_mps2 * math.sin(road_grade_rad)
        )
        locked = FourWheel(*[(w == 0.0 and end_v > 0.0) for w in next_ws])

        self._state = WheelPlantState(
            time_s=self._state.time_s + dt_s,
            position_m=next_pos,
            velocity_mps=next_v,
            wheel_omega_rad_s=FourWheel(*next_ws),
        )
        return WheelPlantStepResult(
            state=self._state,
            slip_ratio=end_slip,
            normal_load_n=loads,
            tyre_force_n=end_fx,
            applied_brake_torque_nm=applied_brake_eff,
            abs_phase=abs_phase,
            locked_wheel=locked,
            stopped_within_step=stopped_within_step,
            hydraulic_pressure_bar=hydraulic_pressure_bar,
            disc_temperature_c=disc_temperature_c,
            fade_factor=fade,
        )
