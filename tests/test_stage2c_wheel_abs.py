"""Stage 2C tests for four-wheel rotational dynamics, tyre-force coupling,
per-wheel ABS control, and stopping behaviour."""

from __future__ import annotations

import math
import pathlib
import sys
import unittest

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1] / "src"))

from vecu_adas.plant import (
    AbsConfig,
    AbsWheelController,
    FourWheel,
    FourWheelSurface,
    FourWheelVehiclePlant,
    LongitudinalVehiclePlant,
    WheelParams,
    VehicleParameters,
    brake_demand_from_total,
)


def run_until_stopped(
    plant: FourWheelVehiclePlant,
    brake_demand_nm: FourWheel,
    dt_s: float,
    drive_torque_nm: FourWheel | None = None,
    grade_rad: float = 0.0,
    max_steps: int = 40000,
) -> list:
    """Run the plant until it reports v == 0, returning per-step results."""
    results = []
    for _ in range(max_steps):
        result = plant.step(
            dt_s,
            brake_torque_demand_nm=brake_demand_nm,
            drive_torque_nm=drive_torque_nm,
            road_grade_rad=grade_rad,
        )
        results.append(result)
        if result.state.velocity_mps == 0.0:
            break
    return results


class TestWheelParamsAndDefaults(unittest.TestCase):
    def test_wheel_param_validation(self) -> None:
        with self.assertRaises(ValueError):
            WheelParams(moment_of_inertia_kg_m2=0.0)
        with self.assertRaises(ValueError):
            WheelParams(radius_m=-0.1)
        with self.assertRaises(ValueError):
            WheelParams(slip_eps_mps=0.0)

    def test_torque_validation(self) -> None:
        plant = FourWheelVehiclePlant(initial_velocity_mps=10.0)
        with self.assertRaises(ValueError):
            plant.step(
                0.01, brake_torque_demand_nm=FourWheel.uniform(-100.0)
            )
        with self.assertRaises(ValueError):
            plant.step(
                0.01, drive_torque_nm=FourWheel.uniform(-100.0)
            )

    def test_plant_defaults_free_rolling_at_zero_speed(self) -> None:
        plant = FourWheelVehiclePlant(initial_velocity_mps=0.0)
        r = plant.step(0.01)
        self.assertEqual(r.state.velocity_mps, 0.0)
        self.assertTrue(all(w == 0.0 for w in r.state.wheel_omega_rad_s))


class TestWheelTorqueBalanceHandCalculation(unittest.TestCase):
    def test_single_step_brake_torque_matches_hand_calc(self) -> None:
        # Free rolling at 20 m/s: omega0 = v / R = 62.5 rad/s (R = 0.32 m).
        plant = FourWheelVehiclePlant(initial_velocity_mps=20.0)
        # 200 N*m brake per wheel, dt = 1 ms -> omega ~= 62.5 - 100*0.001 = 62.4
        # road torque from tiny slip barely perturbs it (+ rolling resistance).
        r = plant.step(
            0.001,
            brake_torque_demand_nm=FourWheel.uniform(200.0),
        )
        self.assertAlmostEqual(r.state.velocity_mps, 20.0, places=2)
        for omega in r.state.wheel_omega_rad_s:
            self.assertAlmostEqual(omega, 62.4, delta=0.05)


class TestCoastdownMatchesPhase1(unittest.TestCase):
    def test_coastdown_v_matches_phase1_and_slip_stays_near_zero(self) -> None:
        v0 = 20.0
        dt = 0.01
        phases = [0.0]
        wheel_plant = FourWheelVehiclePlant(initial_velocity_mps=v0)
        point_plant = LongitudinalVehiclePlant(initial_velocity_mps=v0)

        for _ in range(100):
            w = wheel_plant.step(dt)
            phases.append(w.state.velocity_mps)
            self.assertTrue(
                all(abs(s) <= 0.015 for s in w.slip_ratio),
                f"slip grew during coastdown: {w.slip_ratio}",
            )
            p = point_plant.step(dt)

        v_wheel = wheel_plant.state.velocity_mps
        v_point = point_plant.state.velocity_mps
        self.assertAlmostEqual(v_wheel, v_point, delta=0.02)


class TestAbsBehaviour(unittest.TestCase):
    def test_dry_abs_prevents_lock_and_wins_stopping_distance(self) -> None:
        demand = FourWheel.uniform(2000.0)
        abs_cfg = AbsConfig(slip_upper=0.17, slip_lower=0.12)

        locked_plant = FourWheelVehiclePlant(
            initial_velocity_mps=25.0,
            surfaces=FourWheelSurface.uniform("dry"),
        )
        abs_plant = FourWheelVehiclePlant(
            initial_velocity_mps=25.0,
            surfaces=FourWheelSurface.uniform("dry"),
            abs_config=abs_cfg,
        )

        r_locked = run_until_stopped(locked_plant, demand, dt_s=0.001)
        r_abs = run_until_stopped(abs_plant, demand, dt_s=0.001)

        dist_locked = r_locked[-1].state.position_m
        dist_abs = r_abs[-1].state.position_m
        self.assertLess(dist_abs, dist_locked - 1.0)

        # With ABS, no wheel locks while the car is still moving quickly.
        fast_steps = [r for r in r_abs if r.state.velocity_mps > 2.0]
        self.assertTrue(
            all(not any(r.locked_wheel) for r in fast_steps),
            "ABS must not let wheels lock at speed",
        )
        max_slip = max(
            max(abs(s) for s in r.slip_ratio) for r in fast_steps
        )
        self.assertLess(max_slip, 0.40)

    def test_icy_abs_beats_locked_wheels(self) -> None:
        demand = FourWheel.uniform(2500.0)
        abs_cfg = AbsConfig(slip_upper=0.17, slip_lower=0.12)

        locked = FourWheelVehiclePlant(
            initial_velocity_mps=12.0,
            surfaces=FourWheelSurface.uniform("icy"),
        )
        with_abs = FourWheelVehiclePlant(
            initial_velocity_mps=12.0,
            surfaces=FourWheelSurface.uniform("icy"),
            abs_config=abs_cfg,
        )

        r_locked = run_until_stopped(locked, demand, dt_s=0.002)
        r_abs = run_until_stopped(with_abs, demand, dt_s=0.002)

        self.assertLess(r_abs[-1].state.position_m, r_locked[-1].state.position_m - 6.0)

    def test_split_mu_abs_handles_left_right_independently(self) -> None:
        """Left dry / right icy: each axle keeps its own slip band."""
        surfaces = FourWheelSurface.split_mu(left="dry", right="icy")
        demand = FourWheel.uniform(2000.0)
        abs_cfg = AbsConfig(slip_upper=0.17, slip_lower=0.12)
        plant = FourWheelVehiclePlant(
            initial_velocity_mps=12.0, surfaces=surfaces, abs_config=abs_cfg
        )
        results = run_until_stopped(plant, demand, dt_s=0.002)

        mid_steps = [r for r in results if 3.0 < r.state.velocity_mps < 9.0]
        self.assertTrue(mid_steps)
        # Dry side must generate more braking force than icy side at the same slip.
        self.assertTrue(
            all(
                abs(r.tyre_force_n.fl) > 1.5 * abs(r.tyre_force_n.fr)
                for r in mid_steps
            ),
            "split-mu: dry-side braking force must dominate icy side",
        )
        self.assertTrue(
            all(abs(s) <= 0.70 for r in mid_steps for s in r.slip_ratio)
        )


class TestAbsControllerUnitLogic(unittest.TestCase):
    def test_hysteresis_reduce_rebuild_hold_and_demand_cap(self) -> None:
        cfg = AbsConfig(slip_upper=0.17, slip_lower=0.12, dump_rate_nm_per_s=200_000, rebuild_rate_nm_per_s=120_000)
        ctrl = AbsWheelController(cfg)

        # Under-slip: rebuild toward demand.
        cmd, phase = ctrl.step(demand_nm=2000.0, slip_ratio=0.05, dt_s=0.01)
        self.assertEqual(phase, "rebuild")
        self.assertAlmostEqual(cmd, 1200.0)

        # Over-slip: dump toward zero.
        cmd, phase = ctrl.step(demand_nm=2000.0, slip_ratio=0.25, dt_s=0.01)
        self.assertEqual(phase, "reduce")
        self.assertEqual(cmd, 0.0)

        # In band: hold (clamped by demand).
        ctrl._commanded_nm = 1500.0
        cmd, phase = ctrl.step(demand_nm=2000.0, slip_ratio=0.14, dt_s=0.01)
        self.assertEqual(phase, "hold")
        self.assertEqual(cmd, 1500.0)

        # Never exceed demand; no demand -> zero torque.
        cmd, _ = ctrl.step(demand_nm=0.0, slip_ratio=0.5, dt_s=0.01)
        self.assertEqual(cmd, 0.0)

    def test_demand_validation(self) -> None:
        ctrl = AbsWheelController(AbsConfig())
        with self.assertRaises(ValueError):
            ctrl.step(demand_nm=-100.0, slip_ratio=0.1, dt_s=0.01)
        with self.assertRaises(ValueError):
            ctrl.step(demand_nm=100.0, slip_ratio=0.1, dt_s=-0.01)


class TestTractionDrivePositiveSlip(unittest.TestCase):
    def test_rear_drive_creates_positive_slip_and_vehicle_motion(self) -> None:
        plant = FourWheelVehiclePlant(initial_velocity_mps=0.0)
        drive = FourWheel(0.0, 0.0, 600.0, 600.0)
        results = []
        for _ in range(100):
            results.append(
                plant.step(0.005, drive_torque_nm=drive)
            )

        final = results[-1]
        self.assertGreater(final.state.velocity_mps, 0.2)
        rear_slips = (final.slip_ratio.rl, final.slip_ratio.rr)
        self.assertTrue(all(0.0 < s <= 0.2 for s in rear_slips))
        # Front wheels may lag a little during launch; their slip stays small in magnitude.
        self.assertTrue(all(abs(s) <= 0.2 for s in (final.slip_ratio.fl, final.slip_ratio.fr)))


class TestStopCleanAndHold(unittest.TestCase):
    def test_braking_stops_cleanly_and_holds(self) -> None:
        plant = FourWheelVehiclePlant(initial_velocity_mps=10.0)
        demand = FourWheel.uniform(800.0)  # below peak-torque -> no lock needed
        results = run_until_stopped(plant, demand, dt_s=0.001)

        # Velocity never reversed.
        self.assertTrue(all(r.state.velocity_mps >= 0.0 for r in results))
        self.assertTrue(results[-1].stopped_within_step)
        self.assertEqual(results[-1].state.velocity_mps, 0.0)
        self.assertEqual(results[-1].state.wheel_omega_rad_s.fl, 0.0)

        # After stopping, a further step holds the car still.
        held = plant.step(0.01, brake_torque_demand_nm=demand)
        self.assertEqual(held.state.velocity_mps, 0.0)
        self.assertEqual(held.state.position_m, results[-1].state.position_m)


class TestBrakeDistribution(unittest.TestCase):
    def test_brake_demand_from_total_splits_with_bias(self) -> None:
        demand = brake_demand_from_total(4000.0, front_bias=0.65)
        self.assertAlmostEqual(demand.fl, 1300.0)
        self.assertAlmostEqual(demand.fr, 1300.0)
        self.assertAlmostEqual(demand.rl, 700.0)
        self.assertAlmostEqual(demand.rr, 700.0)
        self.assertAlmostEqual(
            demand.fl + demand.fr + demand.rl + demand.rr, 4000.0, places=9
        )


if __name__ == "__main__":
    unittest.main()
