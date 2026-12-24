"""Stage 5 tests for PID, collision-risk estimation, ACC/AEB, and FSM (Lessons 9–10)."""

from __future__ import annotations

import ast
import math
import pathlib
import sys
import unittest

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1] / "src"))

from vecu_adas.adas import (
    AdasConfig,
    AdasECU,
    AdasInput,
    PidConfig,
    PidController,
    estimate_collision_risk,
)


class TestPidController(unittest.TestCase):
    def test_anti_windup_prevents_runaway_integral(self) -> None:
        pid = PidController(PidConfig(kp=1.0, ki=2.0, kd=0.0, output_min=-2.0, output_max=2.0))
        for _ in range(200):
            out = pid.step(10.0, 0.05)
            self.assertEqual(out, 2.0)
        # Reversing error immediately pulls output back off the ceiling.
        out_neg = pid.step(-5.0, 0.05)
        self.assertLess(out_neg, 2.0)


class TestCollisionRiskAndFSM(unittest.TestCase):
    def test_collision_risk_escalation(self) -> None:
        safe = estimate_collision_risk(60.0, 0.0, 20.0)
        self.assertFalse(safe.warn)
        self.assertTrue(math.isinf(safe.ttc_s))

        warn = estimate_collision_risk(45.0, -20.0, 20.0)
        self.assertTrue(warn.warn)
        self.assertFalse(warn.full_brake)

        full = estimate_collision_risk(15.0, -18.0, 18.0)
        self.assertTrue(full.full_brake)
        self.assertTrue(full.partial_brake)
        self.assertTrue(full.warn)

    def test_adas_fsm_modes_and_aeb_override(self) -> None:
        ecu = AdasECU(AdasConfig())

        # ACC OFF on open road
        out = ecu.step(
            0.02,
            AdasInput(0.0, 20.0, False, False, None, None, acc_enabled=False, acc_set_speed_mps=25.0),
        )
        self.assertEqual(out.mode, "OFF")

        # ACC speed cruise accelerates toward setpoint
        out = ecu.step(
            0.02,
            AdasInput(0.02, 18.0, False, False, None, None, acc_enabled=True, acc_set_speed_mps=25.0),
        )
        self.assertEqual(out.mode, "ACC_SPEED")
        self.assertGreater(out.drive_torque_demand_nm, 0.0)

        # Close slow lead triggers ACC_FOLLOW braking
        out = ecu.step(
            0.02,
            AdasInput(0.04, 22.0, True, False, 30.0, -1.0, acc_enabled=True, acc_set_speed_mps=25.0),
        )
        self.assertEqual(out.mode, "ACC_FOLLOW")
        self.assertGreater(out.brake_torque_demand_nm, 0.0)

        # Imminent obstacle triggers AEB_FULL even when ACC is OFF
        out = ecu.step(
            0.02,
            AdasInput(0.06, 18.0, True, False, 16.0, -18.0, acc_enabled=False, acc_set_speed_mps=25.0),
        )
        self.assertEqual(out.mode, "AEB_FULL")
        self.assertTrue(out.aeb_active)
        self.assertGreater(out.brake_torque_demand_nm, 2000.0)

        # Actuation timeout transitions to FAULT
        out = ecu.step(
            0.02,
            AdasInput(
                0.08, 18.0, False, True, None, None,
                acc_enabled=True, acc_set_speed_mps=25.0, actuation_timeout=True,
            ),
        )
        self.assertEqual(out.mode, "FAULT")
        self.assertEqual(out.drive_torque_demand_nm, 0.0)

    def test_adas_never_imports_vehicle_plant(self) -> None:
        adas_dir = pathlib.Path(__file__).resolve().parents[1] / "src" / "vecu_adas" / "adas"
        for py_file in adas_dir.glob("*.py"):
            tree = ast.parse(py_file.read_text(encoding="utf-8"))
            for node in ast.walk(tree):
                if isinstance(node, ast.Import):
                    for alias in node.names:
                        self.assertNotIn("plant", alias.name)
                elif isinstance(node, ast.ImportFrom) and node.module:
                    self.assertNotIn("plant", node.module)


if __name__ == "__main__":
    unittest.main()
