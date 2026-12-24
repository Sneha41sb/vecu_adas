"""Stage 4 tests for Radar, Ego Speed Sensor, and 2D Kalman Filter (Lesson 11)."""

from __future__ import annotations

import math
import pathlib
import random
import sys
import unittest

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1] / "src"))

from vecu_adas.sensors import (
    EgoSpeedConfig,
    KalmanConfig,
    KalmanFilter2D,
    RadarConfig,
    RadarSensor,
    SensorECU,
)


class TestKalmanFilter2D(unittest.TestCase):
    def test_kalman_reduces_range_measurement_noise(self) -> None:
        kf = KalmanFilter2D(KalmanConfig(accel_process_std_mps2=0.5, range_meas_std_m=1.0))
        rng = random.Random(123)
        raw_sq = 0.0
        filt_sq = 0.0
        dt = 0.02
        r0, rr = 60.0, -5.0
        n = 200
        for k in range(n):
            t = k * dt
            true_r = r0 + rr * t
            z_r = true_r + rng.gauss(0.0, 1.0)
            z_rr = rr + rng.gauss(0.0, 0.35)
            if kf.initialized:
                kf.predict(dt)
            est = kf.update(z_r, z_rr)
            if k >= 30:
                raw_sq += (z_r - true_r) ** 2
                filt_sq += (est.range_m - true_r) ** 2
        self.assertLess(math.sqrt(filt_sq / (n - 30)), math.sqrt(raw_sq / (n - 30)))


class TestRadarAndSensorECU(unittest.TestCase):
    def test_radar_latency_buffer_and_range_limits(self) -> None:
        radar = RadarSensor(
            RadarConfig(range_noise_std_m=0.0, range_rate_noise_std_mps=0.0, latency_s=0.04)
        )
        # Too early: measurement hasn't arrived yet.
        self.assertIsNone(radar.measure(0.00, 40.0, -10.0))
        self.assertIsNone(radar.measure(0.02, 39.8, -10.0))
        m = radar.measure(0.04, 39.6, -10.0)
        self.assertIsNotNone(m)
        self.assertAlmostEqual(m.range_m, 40.0)
        self.assertAlmostEqual(m.capture_time_s, 0.00)

        # Out-of-range target produces no new measurement.
        radar.reset()
        self.assertIsNone(radar.measure(0.0, 200.0, 0.0))

    def test_sensor_ecu_coasts_during_dropout_then_marks_stale(self) -> None:
        ecu = SensorECU(
            radar_config=RadarConfig(
                range_noise_std_m=0.0, range_rate_noise_std_mps=0.0, latency_s=0.0
            ),
            ego_speed_config=EgoSpeedConfig(noise_std_mps=0.0),
            max_coast_age_s=0.20,
        )
        ws = (50.0, 50.0, 50.0, 50.0)
        out0 = ecu.step(0.0, 0.02, wheel_speeds_rad_s=ws, wheel_radius_m=0.32, scene_range_m=50.0, scene_range_rate_mps=-10.0)
        self.assertTrue(out0.track_valid)
        self.assertAlmostEqual(out0.ego_speed_est_mps, 16.0)

        # Inject blackout: filter coasts smoothly for <= 0.20 s.
        ecu.set_radar_faults(forced_dropout=True)
        out_coast = ecu.step(0.10, 0.10, wheel_speeds_rad_s=ws, wheel_radius_m=0.32, scene_range_m=49.0, scene_range_rate_mps=-10.0)
        self.assertTrue(out_coast.radar_dropout_active)
        self.assertTrue(out_coast.track_valid)
        self.assertAlmostEqual(out_coast.filtered_range_m, 49.0, delta=0.5)

        # Beyond max_coast_age_s, track becomes stale/invalid.
        out_stale = ecu.step(0.30, 0.20, wheel_speeds_rad_s=ws, wheel_radius_m=0.32, scene_range_m=47.0, scene_range_rate_mps=-10.0)
        self.assertTrue(out_stale.track_stale)
        self.assertFalse(out_stale.track_valid)
        self.assertIsNone(out_stale.filtered_range_m)


if __name__ == "__main__":
    unittest.main()
