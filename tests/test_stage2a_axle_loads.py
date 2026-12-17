"""Stage 2A tests for static/dynamic axle load transfer and road grade effects."""

from __future__ import annotations

import math
import pathlib
import sys
import unittest

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1] / "src"))

from vecu_adas.plant import (
    LongitudinalVehiclePlant,
    VehicleParameters,
    compute_axle_loads,
)


class TestStage2AAxleLoads(unittest.TestCase):
    """Verify static/dynamic axle loads, grade effects, and parameter sensitivities."""

    def test_geometry_parameter_validation(self) -> None:
        with self.assertRaises(ValueError):
            VehicleParameters(wheelbase_m=0.0)
        with self.assertRaises(ValueError):
            VehicleParameters(cg_height_m=-0.1)
        with self.assertRaises(ValueError):
            VehicleParameters(cg_to_front_axle_m=0.0)
        with self.assertRaises(ValueError):
            VehicleParameters(cg_to_rear_axle_m=-1.0)
        with self.assertRaises(ValueError):
            VehicleParameters(
                wheelbase_m=2.70, cg_to_front_axle_m=1.20, cg_to_rear_axle_m=1.20
            )

        params = VehicleParameters()
        with self.assertRaises(ValueError):
            compute_axle_loads(params, road_grade_rad=math.pi / 2.0)

    def test_static_flat_axle_loads_and_four_wheel_split(self) -> None:
        """Matches Lesson 4 static baseline (8284.0 N front, 6431.0 N rear)."""
        params = VehicleParameters()
        loads = compute_axle_loads(params, road_grade_rad=0.0, accel_mps2=0.0)

        self.assertAlmostEqual(loads.front_axle_n, 8284.0, places=2)
        self.assertAlmostEqual(loads.rear_axle_n, 6431.0, places=2)
        self.assertAlmostEqual(loads.total_normal_n, 14715.0, places=2)
        self.assertAlmostEqual(
            loads.front_axle_n + loads.rear_axle_n, loads.total_normal_n, places=6
        )
        self.assertAlmostEqual(loads.fl_n, 0.5 * loads.front_axle_n, places=6)
        self.assertAlmostEqual(loads.fr_n, 0.5 * loads.front_axle_n, places=6)
        self.assertAlmostEqual(loads.rl_n, 0.5 * loads.rear_axle_n, places=6)
        self.assertAlmostEqual(loads.rr_n, 0.5 * loads.rear_axle_n, places=6)
        self.assertFalse(loads.rear_wheel_lifted)
        self.assertFalse(loads.front_wheel_lifted)

    def test_dynamic_braking_and_acceleration_load_transfer(self) -> None:
        """Matches Lesson 4 hand calculation at -8.0 m/s^2 and verifies squat."""
        params = VehicleParameters()

        brake_loads = compute_axle_loads(params, road_grade_rad=0.0, accel_mps2=-8.0)
        self.assertAlmostEqual(brake_loads.dynamic_transfer_n, 2444.444, places=2)
        self.assertAlmostEqual(brake_loads.front_axle_n, 10728.444, places=2)
        self.assertAlmostEqual(brake_loads.rear_axle_n, 3986.556, places=2)

        accel_loads = compute_axle_loads(params, road_grade_rad=0.0, accel_mps2=4.0)
        self.assertLess(accel_loads.dynamic_transfer_n, 0.0)
        self.assertLess(accel_loads.front_axle_n, accel_loads.static_front_n)
        self.assertGreater(accel_loads.rear_axle_n, accel_loads.static_rear_n)

    def test_uphill_and_downhill_braking_axle_loads(self) -> None:
        """Matches Lesson 4 +/-6 deg grade braking hand calculations."""
        params = VehicleParameters()

        uphill = compute_axle_loads(
            params, road_grade_rad=math.radians(6.0), accel_mps2=-8.0
        )
        self.assertAlmostEqual(uphill.front_axle_n, 10369.7, delta=0.1)
        self.assertAlmostEqual(uphill.rear_axle_n, 4264.65, delta=0.1)
        self.assertAlmostEqual(
            uphill.front_axle_n + uphill.rear_axle_n,
            params.mass_kg * params.gravity_mps2 * math.cos(math.radians(6.0)),
            places=6,
        )

        downhill = compute_axle_loads(
            params, road_grade_rad=math.radians(-6.0), accel_mps2=-8.0
        )
        self.assertAlmostEqual(downhill.front_axle_n, 10996.3, delta=0.1)
        self.assertAlmostEqual(downhill.rear_axle_n, 3638.1, delta=0.1)
        self.assertGreater(downhill.front_axle_n, uphill.front_axle_n)
        self.assertLess(downhill.rear_axle_n, uphill.rear_axle_n)

    def test_wheel_lift_clamping_conserves_total_normal_load(self) -> None:
        """Extreme braking clamps rear axle to 0 N; extreme accel clamps front to 0 N."""
        params = VehicleParameters()
        extreme_brake = compute_axle_loads(params, accel_mps2=-25.0)
        self.assertTrue(extreme_brake.rear_wheel_lifted)
        self.assertFalse(extreme_brake.front_wheel_lifted)
        self.assertEqual(extreme_brake.rear_axle_n, 0.0)
        self.assertAlmostEqual(
            extreme_brake.front_axle_n, extreme_brake.total_normal_n, places=6
        )

        extreme_accel = compute_axle_loads(params, accel_mps2=30.0)
        self.assertTrue(extreme_accel.front_wheel_lifted)
        self.assertFalse(extreme_accel.rear_wheel_lifted)
        self.assertEqual(extreme_accel.front_axle_n, 0.0)
        self.assertAlmostEqual(
            extreme_accel.rear_axle_n, extreme_accel.total_normal_n, places=6
        )

    def test_parameter_sensitivities_cg_wheelbase_mass_and_distribution(self) -> None:
        """Verify physical sensitivity trends for h_cg, L, mass, and l_f/l_r."""
        base = VehicleParameters()
        tall_cg = VehicleParameters(cg_height_m=0.75)
        long_wb = VehicleParameters(
            wheelbase_m=3.10, cg_to_front_axle_m=1.35, cg_to_rear_axle_m=1.75
        )
        heavy = VehicleParameters(mass_kg=2000.0)
        rear_biased = VehicleParameters(
            wheelbase_m=2.70, cg_to_front_axle_m=1.45, cg_to_rear_axle_m=1.25
        )

        a_brake = -8.0
        l_base = compute_axle_loads(base, accel_mps2=a_brake)
        l_tall = compute_axle_loads(tall_cg, accel_mps2=a_brake)
        l_long = compute_axle_loads(long_wb, accel_mps2=a_brake)
        l_heavy = compute_axle_loads(heavy, accel_mps2=a_brake)
        l_rear_bias = compute_axle_loads(rear_biased, accel_mps2=a_brake)

        # Higher CG -> larger load transfer & lighter rear axle under braking
        self.assertGreater(l_tall.dynamic_transfer_n, l_base.dynamic_transfer_n)
        self.assertLess(l_tall.rear_axle_n, l_base.rear_axle_n)

        # Longer wheelbase -> smaller load transfer
        self.assertLess(l_long.dynamic_transfer_n, l_base.dynamic_transfer_n)

        # Higher mass scales loads proportionally, keeping normalized split equal
        self.assertGreater(l_heavy.front_axle_n, l_base.front_axle_n)
        self.assertAlmostEqual(
            l_heavy.front_axle_n / l_heavy.total_normal_n,
            l_base.front_axle_n / l_base.total_normal_n,
            places=6,
        )

        # Rearward CG bias preserves more rear axle normal load under braking
        self.assertGreater(l_rear_bias.rear_axle_n, l_base.rear_axle_n)

    def test_plant_integration_on_grade_reports_dynamic_axle_loads(self) -> None:
        """Plant step acceleration drives front load up and rear load down during braking."""
        plant = LongitudinalVehiclePlant(initial_velocity_mps=25.0)
        grade = math.radians(-5.0)
        plant.step(dt_s=0.05, brake_force_n=10500.0, road_grade_rad=grade)
        loads = plant.compute_axle_loads(road_grade_rad=grade)

        self.assertLess(plant.state.acceleration_mps2, -6.0)
        self.assertGreater(loads.front_axle_n, loads.static_front_n)
        self.assertLess(loads.rear_axle_n, loads.static_rear_n)
        self.assertAlmostEqual(
            loads.front_axle_n + loads.rear_axle_n, loads.total_normal_n, places=6
        )


if __name__ == "__main__":
    unittest.main()
