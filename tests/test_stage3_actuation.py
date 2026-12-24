"""Stage 3 tests for Actuation ECU (Lesson 8)."""

from __future__ import annotations

import math
import pathlib
import sys
import unittest

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1] / "src"))

from vecu_adas.actuation import (
    ActuationCommand,
    ActuationConfig,
    ActuationECU,
    first_order_lag_step,
)


class TestActuationECU(unittest.TestCase):
    def test_first_order_lag_matches_analytical_step(self) -> None:
        val = first_order_lag_step(0.0, 100.0, tau_s=0.15, dt_s=0.15)
        self.assertAlmostEqual(val, 100.0 * (1.0 - math.exp(-1.0)), places=8)
        self.assertEqual(first_order_lag_step(10.0, 50.0, tau_s=0.0, dt_s=0.01), 50.0)

    def test_powertrain_lag_and_front_bias_distribution(self) -> None:
        cfg = ActuationConfig(
            powertrain_tau_s=0.10,
            max_drive_rate_nm_per_s=100_000.0,
            drive_front_bias=0.70,
        )
        ecu = ActuationECU(cfg)
        cmd = ActuationCommand(drive_torque_demand_nm=1000.0)
        for _ in range(10):  # 0.10 s
            status = ecu.step(0.01, cmd)
        self.assertAlmostEqual(
            status.total_drive_torque_nm, 1000.0 * (1.0 - math.exp(-1.0)), delta=2.0
        )
        self.assertAlmostEqual(status.drive_torques_nm.fl, 0.35 * status.total_drive_torque_nm)
        self.assertAlmostEqual(status.drive_torques_nm.rl, 0.15 * status.total_drive_torque_nm)

    def test_brake_override_and_saturation(self) -> None:
        cfg = ActuationConfig(max_brake_torque_nm=5000.0, max_brake_rate_nm_per_s=1_000_000.0)
        ecu = ActuationECU(cfg)
        status = ecu.step(
            0.02,
            ActuationCommand(drive_torque_demand_nm=1200.0, brake_torque_demand_nm=9000.0),
        )
        self.assertTrue(status.brake_override_active)
        self.assertTrue(status.brake_saturated)
        self.assertEqual(status.total_drive_torque_nm, 0.0)
        self.assertEqual(status.total_brake_torque_nm, 5000.0)
        self.assertIn("BRAKE_SAT", status.fault_codes)

    def test_watchdog_timeout_and_diagnostics(self) -> None:
        cfg = ActuationConfig(command_timeout_s=0.05, thermal_warning_c=150.0)
        ecu = ActuationECU(cfg)
        ecu.step(0.02, ActuationCommand(drive_torque_demand_nm=500.0))
        for _ in range(3):
            status = ecu.step(0.02, None, max_disc_temp_c=180.0, min_fade_factor=0.80, abs_active=True)
        self.assertTrue(status.command_timeout)
        self.assertTrue(status.thermal_warning)
        self.assertTrue(status.fade_warning)
        self.assertTrue(status.degraded_mode)
        self.assertIn("CMD_TIMEOUT", status.fault_codes)
        self.assertIn("THERMAL_WARN", status.fault_codes)
        self.assertIn("BRAKE_FADE", status.fault_codes)
        self.assertIn("ABS_ACTIVE", status.fault_codes)

    def test_fault_efficiency_scaling(self) -> None:
        cfg = ActuationConfig(brake_cmd_tau_s=0.0, max_brake_rate_nm_per_s=1_000_000.0)
        ecu = ActuationECU(cfg)
        ecu.set_fault_efficiencies(brake_efficiency=0.6)
        status = ecu.step(0.01, ActuationCommand(brake_torque_demand_nm=2000.0))
        self.assertAlmostEqual(status.total_brake_torque_nm, 1200.0)
        self.assertTrue(status.degraded_mode)
        self.assertIn("BRAKE_DEGRADED", status.fault_codes)

    def test_slew_rate_limiting(self) -> None:
        cfg = ActuationConfig(powertrain_tau_s=0.0, max_drive_rate_nm_per_s=1000.0)
        ecu = ActuationECU(cfg)
        s1 = ecu.step(0.05, ActuationCommand(drive_torque_demand_nm=500.0))
        self.assertAlmostEqual(s1.total_drive_torque_nm, 50.0, places=6)
        s2 = ecu.step(0.05, ActuationCommand(drive_torque_demand_nm=500.0))
        self.assertAlmostEqual(s2.total_drive_torque_nm, 100.0, places=6)


if __name__ == "__main__":
    unittest.main()
