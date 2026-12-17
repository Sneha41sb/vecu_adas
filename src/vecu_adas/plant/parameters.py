"""Documented mechanical parameters for the longitudinal vehicle plant."""

from __future__ import annotations

from dataclasses import dataclass


@dataclass(frozen=True)
class VehicleParameters:
    """Physical parameters for the 1-DOF longitudinal vehicle model (SI units).

    Defaults represent a configurable baseline mid-size passenger sedan rather
    than a single homologated production vehicle. Every parameter is explicitly
    typed, bounded, and documented in ``docs/assumptions.md``.

    Attributes:
        mass_kg: Total vehicle mass including curb weight and payload [kg].
        air_density_kg_m3: Ambient air density [kg/m^3]. Default is ISA sea-level
            dry air at 15 deg C (1.225 kg/m^3).
        drag_coefficient: Aerodynamic drag coefficient Cd [-].
        frontal_area_m2: Vehicle projected frontal area A [m^2].
        rolling_resistance_coeff: Tyre-road rolling resistance coefficient Crr [-].
        gravity_mps2: Standard gravitational acceleration g [m/s^2].
        wheelbase_m: Distance between front and rear axle centerlines L [m].
        cg_height_m: Height of center of gravity above road plane h_cg [m].
        cg_to_front_axle_m: Longitudinal distance from front axle to CG l_f [m].
        cg_to_rear_axle_m: Longitudinal distance from rear axle to CG l_r [m].
    """

    mass_kg: float = 1500.0
    air_density_kg_m3: float = 1.225
    drag_coefficient: float = 0.29
    frontal_area_m2: float = 2.20
    rolling_resistance_coeff: float = 0.011
    gravity_mps2: float = 9.81
    wheelbase_m: float = 2.70
    cg_height_m: float = 0.55
    cg_to_front_axle_m: float = 1.18
    cg_to_rear_axle_m: float = 1.52

    def __post_init__(self) -> None:
        if self.mass_kg <= 0.0:
            raise ValueError(f"mass_kg must be positive, got {self.mass_kg}")
        if self.air_density_kg_m3 < 0.0:
            raise ValueError(
                f"air_density_kg_m3 must be non-negative, got {self.air_density_kg_m3}"
            )
        if self.drag_coefficient < 0.0:
            raise ValueError(
                f"drag_coefficient must be non-negative, got {self.drag_coefficient}"
            )
        if self.frontal_area_m2 < 0.0:
            raise ValueError(
                f"frontal_area_m2 must be non-negative, got {self.frontal_area_m2}"
            )
        if self.rolling_resistance_coeff < 0.0:
            raise ValueError(
                "rolling_resistance_coeff must be non-negative, "
                f"got {self.rolling_resistance_coeff}"
            )
        if self.gravity_mps2 <= 0.0:
            raise ValueError(f"gravity_mps2 must be positive, got {self.gravity_mps2}")
        if self.wheelbase_m <= 0.0:
            raise ValueError(f"wheelbase_m must be positive, got {self.wheelbase_m}")
        if self.cg_height_m < 0.0:
            raise ValueError(
                f"cg_height_m must be non-negative, got {self.cg_height_m}"
            )
        if self.cg_to_front_axle_m <= 0.0:
            raise ValueError(
                f"cg_to_front_axle_m must be positive, got {self.cg_to_front_axle_m}"
            )
        if self.cg_to_rear_axle_m <= 0.0:
            raise ValueError(
                f"cg_to_rear_axle_m must be positive, got {self.cg_to_rear_axle_m}"
            )
        if abs((self.cg_to_front_axle_m + self.cg_to_rear_axle_m) - self.wheelbase_m) > 1e-6:
            raise ValueError(
                "cg_to_front_axle_m + cg_to_rear_axle_m must equal wheelbase_m: "
                f"{self.cg_to_front_axle_m} + {self.cg_to_rear_axle_m} != {self.wheelbase_m}"
            )

    @property
    def aero_drag_factor(self) -> float:
        """Return 0.5 * rho * Cd * A [kg/m], where F_drag = aero_drag_factor * v^2."""
        return 0.5 * self.air_density_kg_m3 * self.drag_coefficient * self.frontal_area_m2
