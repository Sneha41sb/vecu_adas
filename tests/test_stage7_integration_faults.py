"""Stage 7 integration, fault-injection, and timing-analysis tests (Lessons 13–14)."""

from __future__ import annotations

import pathlib
import sys
import tempfile
import unittest

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1] / "src"))

from vecu_adas.analysis import compute_validation_metrics
from vecu_adas.analysis.runner import export_csv, export_timeseries_csv
from vecu_adas.sim import ClosedLoopSimulation, builtin_scenarios


class TestClosedLoopIntegration(unittest.TestCase):
    def test_acc_cruise_tracks_set_speed(self) -> None:
        sc = builtin_scenarios()["acc_cruise"]
        res = ClosedLoopSimulation(sc).run()
        m = compute_validation_metrics(res, acc_set_speed_mps=sc.acc_set_speed_mps)
        self.assertFalse(m.collision)
        self.assertLess(m.rms_speed_error_mps, 0.8)
        self.assertGreater(m.adas_timing.count, 0)
        self.assertGreater(m.can_avg_latency_ms, 0.0)

    def test_acc_follow_avoids_collision_with_braking_lead(self) -> None:
        sc = builtin_scenarios()["acc_follow_lead_braking"]
        res = ClosedLoopSimulation(sc).run()
        m = compute_validation_metrics(res)
        self.assertFalse(m.collision)
        self.assertGreater(m.min_range_m, 2.0)

    def test_aeb_avoids_stationary_obstacle_dry_and_mitigates_low_mu(self) -> None:
        scenarios = builtin_scenarios()
        # On dry asphalt, TTC-based AEB stops cleanly with zero collision.
        res_dry = ClosedLoopSimulation(scenarios["aeb_stationary_dry"]).run()
        m_dry = compute_validation_metrics(res_dry)
        self.assertTrue(m_dry.aeb_triggered)
        self.assertFalse(m_dry.collision, f"Collision on dry (min gap {m_dry.min_range_m})")
        self.assertAlmostEqual(m_dry.final_ego_speed_mps, 0.0, places=2)

        # On wet and icy surfaces without road-mu preview, AEB cannot beat
        # tyre-road physics from TTC=1.3 s, but strongly reduces impact speed
        # while capping deceleration near the surface friction limit.
        res_wet = ClosedLoopSimulation(scenarios["aeb_stationary_wet"]).run()
        m_wet = compute_validation_metrics(res_wet)
        self.assertTrue(m_wet.aeb_triggered)
        self.assertLess(m_wet.max_decel_mps2, 6.6)
        self.assertLess(m_wet.final_ego_speed_mps, 2.0)

        res_icy = ClosedLoopSimulation(scenarios["aeb_stationary_icy"]).run()
        m_icy = compute_validation_metrics(res_icy)
        self.assertTrue(m_icy.aeb_triggered)
        self.assertLess(m_icy.max_decel_mps2, 2.5)
        self.assertLess(m_icy.final_ego_speed_mps, scenarios["aeb_stationary_icy"].initial_ego_speed_mps * 0.6)

    def test_aeb_handles_radar_dropout_and_can_drop_faults(self) -> None:
        scenarios = builtin_scenarios()
        res_radar = ClosedLoopSimulation(scenarios["aeb_radar_dropout"]).run()
        m_radar = compute_validation_metrics(res_radar)
        self.assertGreater(m_radar.radar_dropout_steps, 0)
        self.assertTrue(m_radar.aeb_triggered)
        self.assertFalse(m_radar.collision)
        self.assertAlmostEqual(m_radar.final_ego_speed_mps, 0.0, places=2)

        res_can = ClosedLoopSimulation(scenarios["aeb_can_drop"]).run()
        m_can = compute_validation_metrics(res_can)
        self.assertGreater(m_can.can_drop_rate, 0.0)
        self.assertTrue(m_can.aeb_triggered)
        self.assertFalse(m_can.collision)
        self.assertAlmostEqual(m_can.final_ego_speed_mps, 0.0, places=2)

    def test_split_mu_and_degraded_brake_scenarios(self) -> None:
        scenarios = builtin_scenarios()
        res_split = ClosedLoopSimulation(scenarios["aeb_split_mu"]).run()
        m_split = compute_validation_metrics(res_split)
        self.assertTrue(m_split.aeb_triggered)
        self.assertGreater(m_split.abs_active_fraction, 0.05)
        self.assertLess(m_split.max_decel_mps2, 6.2)

        res_deg = ClosedLoopSimulation(scenarios["aeb_brake_degraded"]).run()
        m_deg = compute_validation_metrics(res_deg)
        self.assertTrue(m_deg.degraded_triggered)
        self.assertTrue(m_deg.aeb_triggered)
        self.assertLess(m_deg.final_ego_speed_mps, 3.0)

    def test_uphill_grade_downhill_fade_and_radar_bias(self) -> None:
        scenarios = builtin_scenarios()

        # Uphill +5 deg: ACC PID + feedforward holds 25 m/s closely.
        sc_up = scenarios["acc_uphill_grade"]
        m_up = compute_validation_metrics(
            ClosedLoopSimulation(sc_up).run(), acc_set_speed_mps=sc_up.acc_set_speed_mps
        )
        self.assertLess(m_up.rms_speed_error_mps, 1.5)

        # Downhill -7 deg sustained braking heats discs above fade onset (150 C).
        sc_dn = scenarios["downhill_brake_fade"]
        m_dn = compute_validation_metrics(
            ClosedLoopSimulation(sc_dn).run(), acc_set_speed_mps=sc_dn.acc_set_speed_mps
        )
        self.assertGreater(m_dn.peak_disc_temp_c, 150.0)
        self.assertLess(m_dn.min_fade_factor, 1.0)

        # Radar bias fault (+6 m) delays AEB triggering and shrinks minimum gap vs clean dry.
        res_clean = ClosedLoopSimulation(scenarios["aeb_stationary_dry"]).run()
        res_bias = ClosedLoopSimulation(scenarios["aeb_radar_bias"]).run()
        m_clean = compute_validation_metrics(res_clean)
        m_bias = compute_validation_metrics(res_bias)
        self.assertTrue(m_bias.aeb_triggered)
        self.assertLess(m_bias.min_range_m, m_clean.min_range_m)

    def test_can_trace_integrity_and_csv_exports(self) -> None:
        sc = builtin_scenarios()["aeb_stationary_dry"]
        sim = ClosedLoopSimulation(sc, record_can_trace=True)
        res = sim.run()
        trace = sim.can_bus.trace
        self.assertGreater(len(trace), 50)
        last_seq: dict[int, int] = {}
        for frame in trace:
            self.assertTrue(0 <= frame.arb_id <= 0x7FF)
            self.assertGreaterEqual(frame.rx_time_s, frame.tx_time_s)
            if frame.arb_id in last_seq:
                self.assertGreater(frame.seq, last_seq[frame.arb_id])
            last_seq[frame.arb_id] = frame.seq

        m = compute_validation_metrics(res)
        with tempfile.TemporaryDirectory() as tmp:
            summary_csv = pathlib.Path(tmp) / "summary.csv"
            ts_csv = pathlib.Path(tmp) / "ts.csv"
            export_csv([m], summary_csv)
            export_timeseries_csv(res, ts_csv, stride=10)
            self.assertGreater(len(summary_csv.read_text(encoding="utf-8").splitlines()), 1)
            self.assertGreater(len(ts_csv.read_text(encoding="utf-8").splitlines()), 50)


if __name__ == "__main__":
    unittest.main()
