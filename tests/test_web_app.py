"""Tests for the interactive VECU-ADAS web workbench backend."""

from __future__ import annotations

import pathlib
import sys
import unittest

REPO_ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO_ROOT / "src"))
sys.path.insert(0, str(REPO_ROOT / "scripts"))

import web_app


class TestWebWorkbenchBackend(unittest.TestCase):
    def test_all_vehicle_archetypes_run_dry_aeb_safely(self) -> None:
        sc = web_app.SCENARIO_PRESETS["aeb_dry"]
        for key, veh in web_app.VEHICLE_PRESETS.items():
            res = web_app.run_simulation_payload({"vehicle": veh, "scenario": sc})
            self.assertIn(res["verdict"], ("PASS", "COLLISION"), msg=key)
            self.assertGreater(len(res["series"]["t"]), 50)
            self.assertEqual(res["metrics"]["collision"], False, msg=f"Unexpected collision for {key}")
            self.assertTrue(res["insights"])

    def test_mountain_fade_and_fault_presets_trigger_insights(self) -> None:
        res_fade = web_app.run_simulation_payload(
            {"vehicle": web_app.VEHICLE_PRESETS["van"], "scenario": web_app.SCENARIO_PRESETS["mountain_fade"]}
        )
        self.assertGreater(res_fade["metrics"]["peak_disc_temp_c"], 150.0)
        self.assertLess(res_fade["metrics"]["min_fade_factor"], 1.0)

        res_wear = web_app.run_simulation_payload(
            {"vehicle": web_app.VEHICLE_PRESETS["ev_suv"], "scenario": web_app.SCENARIO_PRESETS["brake_wear"]}
        )
        self.assertTrue(res_wear["metrics"]["degraded_triggered"])

    def test_dashboard_html_contains_key_controls(self) -> None:
        self.assertIn("Choose Vehicle", web_app.DASHBOARD_HTML)
        self.assertIn("Save as Baseline", web_app.DASHBOARD_HTML)
        self.assertIn("Export CSV", web_app.DASHBOARD_HTML)


if __name__ == "__main__":
    unittest.main()
