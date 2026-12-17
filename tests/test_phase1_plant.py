"""Phase 1 acceptance tests for the longitudinal vehicle dynamics plant."""

from __future__ import annotations

import math
import pathlib
import sys
import unittest

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1] / "src"))

from vecu_adas.plant import LongitudinalVehiclePlant, VehicleParameters


class TestPhase1VehiclePlant(unittest.TestCase):
    """Verify Phase 1 mechanical equations, conservation laws, and integrators."""

    def test_parameter_and_input_validation(self) -> None:
        with self.assertRaises(ValueError):
            VehicleParameters(mass_kg=0.0)
        with self.assertRaises(ValueError):
            VehicleParameters(drag_coefficient=-0.1)
        with self.assertRaises(ValueError):
            VehicleParameters(rolling_resistance_coeff=-0.001)
        with self.assertRaises(ValueError):
            LongitudinalVehiclePlant(initial_velocity_mps=-1.0)
        with self.assertRaises(ValueError):
            LongitudinalVehiclePlant(integrator="invalid")  # type: ignore[arg-type]

        plant = LongitudinalVehiclePlant()
        with self.assertRaises(ValueError):
            plant.step(dt_s=0.0)
        with self.assertRaises(ValueError):
            plant.step(dt_s=0.01, brake_force_n=-50.0)
        with self.assertRaises(ValueError):
            plant.step(dt_s=0.01, road_grade_rad=math.pi / 2.0)

    def test_instantaneous_fbd_acceleration_flat_and_downhill(self) -> None:
        """Matches Lesson 2 worked numerical example (baseline sedan at 25 m/s)."""
        params = VehicleParameters()
        plant = LongitudinalVehiclePlant(params=params)

        a_flat = plant.compute_acceleration(
            velocity_mps=25.0,
            tractive_force_n=0.0,
            brake_force_n=10500.0,
            road_grade_rad=0.0,
        )
        self.assertAlmostEqual(a_flat, -7.27073, places=3)

        theta_down = math.radians(-5.0)
        a_downhill = plant.compute_acceleration(
            velocity_mps=25.0,
            tractive_force_n=0.0,
            brake_force_n=10500.0,
            road_grade_rad=theta_down,
        )
        self.assertAlmostEqual(a_downhill, -6.41534, places=3)

    def test_zero_input_coastdown_matches_analytical_solution(self) -> None:
        """Coastdown velocity and distance match analytical nonlinear ODE solution."""
        params = VehicleParameters()
        v0 = 30.0  # m/s (108 km/h)
        dt = 0.05
        plant = LongitudinalVehiclePlant(
            params=params, initial_velocity_mps=v0, integrator="rk4"
        )

        k = params.aero_drag_factor
        r0 = params.rolling_resistance_coeff * params.mass_kg * params.gravity_mps2
        a_d = k / params.mass_kg
        v_c = math.sqrt(r0 / k)

        # Analytical stopping time and coastdown distance
        t_stop_exact = math.atan(v0 / v_c) / (a_d * v_c)
        s_stop_exact = (params.mass_kg / (2.0 * k)) * math.log(1.0 + (k * v0 * v0) / r0)

        # Check mid-coastdown velocity at t = 20 s against exact analytical trajectory
        steps_20s = int(round(20.0 / dt))
        for _ in range(steps_20s):
            plant.step(dt_s=dt)

        v_exact_20s = v_c * math.tan(math.atan(v0 / v_c) - a_d * v_c * 20.0)
        self.assertAlmostEqual(plant.state.velocity_mps, v_exact_20s, delta=1e-4)

        # Continue coastdown until full stop
        while plant.state.velocity_mps > 0.0 and plant.state.time_s < t_stop_exact + 5.0:
            plant.step(dt_s=dt)

        self.assertEqual(plant.state.velocity_mps, 0.0)
        rel_dist_err = abs(plant.state.position_m - s_stop_exact) / s_stop_exact
        self.assertLess(rel_dist_err, 1e-4)

    def test_constant_braking_stopping_distance_and_no_reversal(self) -> None:
        """Pure braking stop matches v0^2 / (2*a) within <0.5% and holds v = 0."""
        params = VehicleParameters(
            mass_kg=1500.0,
            drag_coefficient=0.0,
            rolling_resistance_coeff=0.0,
        )
        v0 = 25.0
        brake_force = 10500.0  # a = -7.0 m/s^2
        a_dec = brake_force / params.mass_kg
        expected_distance = (v0 * v0) / (2.0 * a_dec)

        plant = LongitudinalVehiclePlant(params=params, initial_velocity_mps=v0)
        dt = 0.01
        stopped_steps = 0
        for _ in range(1000):
            res = plant.step(dt_s=dt, brake_force_n=brake_force)
            self.assertGreaterEqual(res.state.velocity_mps, 0.0)
            if res.state.velocity_mps == 0.0:
                stopped_steps += 1

        self.assertGreater(stopped_steps, 100)
        rel_error = abs(plant.state.position_m - expected_distance) / expected_distance
        self.assertLess(rel_error, 0.005)
        self.assertEqual(plant.state.velocity_mps, 0.0)
        self.assertEqual(plant.state.acceleration_mps2, 0.0)

    def test_step_size_convergence_and_rk4_accuracy_over_euler(self) -> None:
        """Halving dt reduces numerical error and RK4 outperforms Euler at coarse dt."""
        params = VehicleParameters()
        v0 = 35.0
        horizon_s = 10.0

        def run_sim(integrator: str, dt: float) -> float:
            plant = LongitudinalVehiclePlant(
                params=params, initial_velocity_mps=v0, integrator=integrator  # type: ignore[arg-type]
            )
            steps = int(round(horizon_s / dt))
            for _ in range(steps):
                plant.step(dt_s=dt)
            return plant.state.velocity_mps

        # Reference fine RK4 solution
        v_ref = run_sim("rk4", 0.001)

        err_euler_coarse = abs(run_sim("euler", 0.2) - v_ref)
        err_euler_fine = abs(run_sim("euler", 0.1) - v_ref)
        err_rk4_coarse = abs(run_sim("rk4", 0.2) - v_ref)

        self.assertLess(err_euler_fine, err_euler_coarse)
        self.assertLess(err_rk4_coarse, err_euler_fine)
        self.assertLess(err_rk4_coarse, 1e-6)

    def test_standstill_rolling_breakaway_threshold(self) -> None:
        """Vehicle remains at rest until tractive force exceeds Crr * m * g."""
        params = VehicleParameters()
        rolling_hold = params.rolling_resistance_coeff * params.mass_kg * params.gravity_mps2

        plant = LongitudinalVehiclePlant(params=params, initial_velocity_mps=0.0)
        res_below = plant.step(dt_s=0.1, tractive_force_n=0.5 * rolling_hold)
        self.assertEqual(res_below.state.velocity_mps, 0.0)
        self.assertEqual(res_below.state.position_m, 0.0)

        res_above = plant.step(dt_s=0.1, tractive_force_n=rolling_hold + 1500.0)
        self.assertGreater(res_above.state.velocity_mps, 0.0)
        self.assertGreater(res_above.state.position_m, 0.0)


if __name__ == "__main__":
    unittest.main()
