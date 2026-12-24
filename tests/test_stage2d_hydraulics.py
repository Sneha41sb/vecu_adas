"""Stage 2D tests for brake hydraulic lag and thermal brake fade."""

from __future__ import annotations

import math
import pathlib
import sys
import unittest

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1] / "src"))

from vecu_adas.plant import (
    AbsConfig,
    FourWheel,
    FourWheelSurface,
    FourWheelVehiclePlant,
    HydraulicsConfig,
    WheelBrakeState,
    brake_demand_from_total,
    fade_factor,
    first_order_pressure_step,
    thermal_step,
)


class TestHydraulicsConfigValidation(unittest.TestCase):
    def test_parameter_validation(self) -> None:
        with self.assertRaises(ValueError):
            HydraulicsConfig(tau_s=0.0)
        with self.assertRaises(ValueError):
            HydraulicsConfig(tau_s=-0.1)
        with self.assertRaises(ValueError):
            HydraulicsConfig(brake_torque_per_bar_nm=0.0)
        with self.assertRaises(ValueError):
            HydraulicsConfig(fade_rate_per_c=0.0)
        with self.assertRaises(ValueError):
            HydraulicsConfig(max_fade_loss_fraction=1.0)
        with self.assertRaises(ValueError):
            HydraulicsConfig(max_fade_loss_fraction=1.5)
        with self.assertRaises(ValueError):
            HydraulicsConfig(disc_heat_capacity_j_per_k=0.0)
        with self.assertRaises(ValueError):
            HydraulicsConfig(cooling_coeff_w_per_k=-1.0)
        # Valid config constructed cleanly.
        cfg = HydraulicsConfig()
        self.assertEqual(cfg.tau_s, 0.10)
        self.assertEqual(cfg.fade_onset_c, 150.0)


class TestFirstOrderPressureLag(unittest.TestCase):
    def test_exact_solution_at_one_time_constant(self) -> None:
        cfg = HydraulicsConfig(tau_s=0.10)
        p_next = first_order_pressure_step(0.0, 20.0, cfg.tau_s, cfg.tau_s)
        self.assertAlmostEqual(p_next, 20.0 * (1.0 - math.exp(-1.0)), places=6)

    def test_pressure_never_overshoots_command(self) -> None:
        p = 0.0
        for _ in range(20):  # 2 s with tau = 0.1
            p = first_order_pressure_step(p, 10.0, 0.10, 0.10)
            self.assertLessEqual(p, 10.0)
        self.assertAlmostEqual(p, 10.0 * (1.0 - math.exp(-20)), places=4)

    def test_step_size_invariance_exact_zoh(self) -> None:
        # One step of 0.2 s equals two steps of 0.1 s exactly (ZOH solution).
        p_single = first_order_pressure_step(0.0, 40.0, 0.10, 0.20)
        p_split = first_order_pressure_step(0.0, 40.0, 0.10, 0.10)
        p_split = first_order_pressure_step(p_split, 40.0, 0.10, 0.10)
        self.assertAlmostEqual(p_single, p_split, places=10)

    def test_validation(self) -> None:
        with self.assertRaises(ValueError):
            first_order_pressure_step(0.0, 10.0, 0.10, 0.0)
        with self.assertRaises(ValueError):
            first_order_pressure_step(0.0, 10.0, 0.0, 0.10)


class TestFadeFactor(unittest.TestCase):
    def test_no_fade_below_onset(self) -> None:
        cfg = HydraulicsConfig()
        self.assertEqual(fade_factor(cfg.T_ambient_c, cfg), 1.0)
        self.assertEqual(fade_factor(cfg.fade_onset_c, cfg), 1.0)

    def test_linear_fade_above_onset(self) -> None:
        cfg = HydraulicsConfig(fade_rate_per_c=0.002, fade_onset_c=150.0)
        # +50 C above onset -> 10% torque loss.
        self.assertAlmostEqual(fade_factor(200.0, cfg), 0.90, places=6)

    def test_fade_capped_at_max_loss(self) -> None:
        cfg = HydraulicsConfig(
            fade_rate_per_c=0.010, max_fade_loss_fraction=0.50, fade_onset_c=150.0
        )
        # Very hot disc: loss capped at 50%.
        self.assertAlmostEqual(fade_factor(1500.0, cfg), 0.50, places=6)


class TestThermalStep(unittest.TestCase):
    def test_no_cooling_linear_heat_rise(self) -> None:
        cfg = HydraulicsConfig(cooling_coeff_w_per_k=0.0)
        T0 = thermal_step(25.0, 20000.0, cfg, 0.1)
        self.assertAlmostEqual(T0, 25.0 + 20000.0 * 0.1 / 2000.0, places=6)

    def test_cooling_limits_equilibrium(self) -> None:
        cfg = HydraulicsConfig(
            cooling_coeff_w_per_k=1000.0,
            disc_heat_capacity_j_per_k=2000.0,
        )
        # Thermal time constant tau_th = C / UA = 2.0 s.
        # At t = 1.0 s (0.5 * tau_th), T matches exact analytical step response.
        t_inf = 25.0 + 10000.0 / 1000.0
        t_1s = thermal_step(25.0, 10000.0, cfg, 1.0)
        self.assertAlmostEqual(t_1s, t_inf + (25.0 - t_inf) * math.exp(-0.5), places=6)
        # At t = 30.0 s (15 * tau_th), disc reaches steady-state equilibrium.
        t_ss = thermal_step(25.0, 10000.0, cfg, 30.0)
        self.assertAlmostEqual(t_ss, t_inf, places=4)


class TestWheelBrakeStateDefaults(unittest.TestCase):
    def test_default_state(self) -> None:
        wh = WheelBrakeState()
        self.assertEqual(wh.p_actual_bar, 0.0)
        self.assertEqual(wh.disc_temp_c, 25.0)


class TestPlantHydraulicLag(unittest.TestCase):
    def test_brake_torque_ramps_up_with_time_constant(self) -> None:
        cfg = HydraulicsConfig(tau_s=0.10)
        plant = FourWheelVehiclePlant(initial_velocity_mps=20.0, hydraulics_config=cfg)
        demand = FourWheel.uniform(500.0)  # 500 N*m per wheel

        applied_over_time = []
        for _ in range(150):  # 0.15 s
            r = plant.step(0.001, brake_torque_demand_nm=demand)
            applied_over_time.append(r.applied_brake_torque_nm.fl)

        # At t = 0.1 s applied torque should be demand * (1 - e^-1).
        self.assertAlmostEqual(
            applied_over_time[99], 500.0 * (1.0 - math.exp(-1.0)), places=1
        )
        # At t = 0.15 s: demand * (1 - e^-1.5).
        self.assertAlmostEqual(
            applied_over_time[-1], 500.0 * (1.0 - math.exp(-1.5)), places=1
        )

    def test_without_hydraulics_torque_applied_immediately(self) -> None:
        plant = FourWheelVehiclePlant(initial_velocity_mps=20.0)
        demand = FourWheel.uniform(500.0)
        r = plant.step(0.001, brake_torque_demand_nm=demand)
        self.assertAlmostEqual(r.applied_brake_torque_nm.fl, 500.0)
        self.assertIsNone(r.hydraulic_pressure_bar)
        self.assertIsNone(r.disc_temperature_c)
        self.assertIsNone(r.fade_factor)

    def test_result_includes_hydraulic_state_when_configured(self) -> None:
        cfg = HydraulicsConfig()
        plant = FourWheelVehiclePlant(initial_velocity_mps=20.0, hydraulics_config=cfg)
        demand = FourWheel.uniform(100.0)
        r = plant.step(0.001, brake_torque_demand_nm=demand)
        self.assertIsNotNone(r.hydraulic_pressure_bar)
        self.assertIsNotNone(r.disc_temperature_c)
        self.assertIsNotNone(r.fade_factor)
        self.assertGreater(r.fade_factor.fl, 0.99)  # cold disc, no fade yet

    def test_hydraulic_lag_increases_stopping_distance(self) -> None:
        demand = brake_demand_from_total(4 * 800.0)
        cfg = HydraulicsConfig(tau_s=0.10)

        plant_lag = FourWheelVehiclePlant(initial_velocity_mps=25.0, hydraulics_config=cfg)
        plant_none = FourWheelVehiclePlant(initial_velocity_mps=25.0)

        dist_lag = None
        dist_none = None
        for _ in range(20000):
            r_lag = plant_lag.step(0.001, brake_torque_demand_nm=demand)
            r_none = plant_none.step(0.001, brake_torque_demand_nm=demand)
            if r_lag.state.velocity_mps == 0.0 and dist_lag is None:
                dist_lag = r_lag.state.position_m
            if r_none.state.velocity_mps == 0.0 and dist_none is None:
                dist_none = r_none.state.position_m
            if dist_lag is not None and dist_none is not None:
                break

        self.assertIsNotNone(dist_lag)
        self.assertIsNotNone(dist_none)
        # Lag means braking torque is not available instantly -> longer stop.
        self.assertGreater(dist_lag, dist_none + 0.5)


class TestPlantThermalFadeEngages(unittest.TestCase):
    def test_disc_heats_and_fade_factor_drops_during_hard_stop(self) -> None:
        # Gentle braking from 50 m/s keeps wheels rolling, so pad-disc slip
        # dissipates a large fraction of the KE into each disc (~469 kJ per
        # wheel), enough to cross the 150 C fade onset.
        cfg = HydraulicsConfig(tau_s=0.05)
        plant = FourWheelVehiclePlant(
            initial_velocity_mps=50.0, hydraulics_config=cfg,
        )
        demand = FourWheel.uniform(500.0)

        results = []
        max_temp = 0.0
        min_fade = 1.0
        while True:
            r = plant.step(0.002, brake_torque_demand_nm=demand)
            results.append(r)
            if r.disc_temperature_c is not None:
                max_temp = max(max_temp, max(r.disc_temperature_c))
                min_fade = min(min_fade, min(r.fade_factor))
            if r.state.velocity_mps == 0.0:
                break
            if len(results) > 60000:
                self.fail("vehicle did not stop")

        self.assertGreater(max_temp, 150.0, "disc should exceed fade onset temperature")
        self.assertLess(min_fade, 1.0, "fade factor should drop below unity")
        self.assertGreater(min_fade, 0.0, "torque should never drop to zero from fade")
        # Once hot, effective torque stays below the pressure-based torque.
        hot_steps = [r for r in results if r.fade_factor is not None and min(r.fade_factor) < 1.0]
        self.assertTrue(hot_steps)
        for r in hot_steps[-20:]:
            self.assertTrue(all(f < 1.0 for f in r.fade_factor))


if __name__ == "__main__":
    unittest.main()
