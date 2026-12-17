"""Stage 2B (Part 1) tests for slip ratio, piecewise/Pacejka tyre force, and surfaces."""

from __future__ import annotations

import pathlib
import sys
import unittest

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1] / "src"))

from vecu_adas.plant import (
    FourWheelSurface,
    RoadSurface,
    compute_longitudinal_slip,
    compute_tyre_force,
    get_surface_preset,
)


class TestStage2BTyreModel(unittest.TestCase):
    """Verify slip-based longitudinal tyre forces, presets, and validation."""

    def test_surface_and_input_validation(self) -> None:
        with self.assertRaises(ValueError):
            RoadSurface("bad", mu_peak=-0.1, mu_slide=0.0, optimal_slip=0.1, pacejka_b=10.0, pacejka_c=1.65, pacejka_e=0.2)
        with self.assertRaises(ValueError):
            RoadSurface("bad", mu_peak=0.8, mu_slide=0.9, optimal_slip=0.1, pacejka_b=10.0, pacejka_c=1.65, pacejka_e=0.2)
        with self.assertRaises(ValueError):
            RoadSurface("bad", mu_peak=0.8, mu_slide=0.6, optimal_slip=1.0, pacejka_b=10.0, pacejka_c=1.65, pacejka_e=0.2)
        with self.assertRaises(ValueError):
            get_surface_preset("gravel")
        with self.assertRaises(ValueError):
            compute_longitudinal_slip(20.0, 50.0, wheel_radius_m=0.0)

        dry = get_surface_preset("dry")
        with self.assertRaises(ValueError):
            compute_tyre_force(slip_ratio=1.2, normal_load_n=4000.0, surface=dry)
        with self.assertRaises(ValueError):
            compute_tyre_force(slip_ratio=0.1, normal_load_n=-10.0, surface=dry)
        with self.assertRaises(ValueError):
            compute_tyre_force(slip_ratio=0.1, normal_load_n=4000.0, surface=dry, model="magic")  # type: ignore[arg-type]

    def test_longitudinal_slip_ratio_regimes_and_low_speed_regularization(self) -> None:
        r = 0.32
        # Free rolling: omega * R == v
        self.assertAlmostEqual(
            compute_longitudinal_slip(20.0, 20.0 / r, wheel_radius_m=r), 0.0, places=9
        )
        # Locked wheel while moving forward: omega == 0 -> -1.0
        self.assertAlmostEqual(
            compute_longitudinal_slip(20.0, 0.0, wheel_radius_m=r), -1.0, places=9
        )
        # Optimal 15% braking slip: omega * R = 0.85 * v
        self.assertAlmostEqual(
            compute_longitudinal_slip(20.0, (0.85 * 20.0) / r, wheel_radius_m=r),
            -0.15,
            places=9,
        )
        # Wheelspin from rest: v == 0, omega > 0 -> +1.0
        self.assertAlmostEqual(
            compute_longitudinal_slip(0.0, 5.0 / r, wheel_radius_m=r), 1.0, places=9
        )
        # Standstill zero speed, zero wheel speed -> regularizes cleanly to 0.0
        self.assertEqual(compute_longitudinal_slip(0.0, 0.0, wheel_radius_m=r), 0.0)

    def test_piecewise_tyre_curve_matches_lesson5_numbers_and_saturation(self) -> None:
        """Matches Lesson 5 worked example: F_z=4142 N on dry asphalt."""
        dry = get_surface_preset("dry")
        fz = 4142.0

        zero_slip = compute_tyre_force(0.0, fz, dry, model="piecewise")
        self.assertEqual(zero_slip.longitudinal_force_n, 0.0)
        self.assertFalse(zero_slip.is_saturated)

        peak = compute_tyre_force(-0.15, fz, dry, model="piecewise")
        self.assertAlmostEqual(peak.longitudinal_force_n, -3934.9, places=2)
        self.assertAlmostEqual(peak.braking_slip_magnitude, 0.15, places=6)
        self.assertTrue(peak.is_saturated)
        self.assertFalse(peak.is_post_peak_sliding)

        locked = compute_tyre_force(-1.0, fz, dry, model="piecewise")
        self.assertAlmostEqual(locked.longitudinal_force_n, -3230.76, places=2)
        self.assertTrue(locked.is_saturated)
        self.assertTrue(locked.is_post_peak_sliding)
        # Locked wheel produces less braking force than optimal slip!
        self.assertLess(abs(locked.longitudinal_force_n), abs(peak.longitudinal_force_n))

    def test_pacejka_magic_formula_symmetry_and_post_peak_drop(self) -> None:
        dry = get_surface_preset("dry")
        fz = 4142.0

        peak = compute_tyre_force(-0.15, fz, dry, model="pacejka")
        pos_peak = compute_tyre_force(0.15, fz, dry, model="pacejka")
        locked = compute_tyre_force(-1.0, fz, dry, model="pacejka")

        self.assertAlmostEqual(peak.longitudinal_force_n, -pos_peak.longitudinal_force_n, places=9)
        self.assertAlmostEqual(peak.longitudinal_force_n, -3930.5, delta=1.0)
        self.assertAlmostEqual(locked.longitudinal_force_n, -2654.5, delta=1.0)
        self.assertLess(abs(locked.longitudinal_force_n), abs(peak.longitudinal_force_n))

    def test_dry_wet_icy_and_split_mu_surfaces(self) -> None:
        fz = 4000.0
        for model in ("piecewise", "pacejka"):
            f_dry = abs(compute_tyre_force(-0.12, fz, get_surface_preset("dry"), model=model).longitudinal_force_n)  # type: ignore[arg-type]
            f_wet = abs(compute_tyre_force(-0.12, fz, get_surface_preset("wet"), model=model).longitudinal_force_n)  # type: ignore[arg-type]
            f_ice = abs(compute_tyre_force(-0.12, fz, get_surface_preset("icy"), model=model).longitudinal_force_n)  # type: ignore[arg-type]
            self.assertGreater(f_dry, f_wet)
            self.assertGreater(f_wet, f_ice)

        split = FourWheelSurface.split_mu(left="dry", right="icy")
        left_res = compute_tyre_force(-0.15, fz, split.fl)
        right_res = compute_tyre_force(-0.15, fz, split.fr)
        self.assertGreater(abs(left_res.longitudinal_force_n), 4.0 * abs(right_res.longitudinal_force_n))

    def test_lifted_wheel_produces_zero_tyre_force(self) -> None:
        dry = get_surface_preset("dry")
        for model in ("piecewise", "pacejka"):
            res = compute_tyre_force(-0.15, 0.0, dry, model=model)  # type: ignore[arg-type]
            self.assertEqual(res.longitudinal_force_n, 0.0)
            self.assertEqual(res.effective_mu, 0.0)


if __name__ == "__main__":
    unittest.main()
