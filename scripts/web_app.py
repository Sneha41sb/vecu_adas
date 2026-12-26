"""Zero-dependency interactive web dashboard for VECU-ADAS (industry SIL workbench).

Launch:
    PYTHONPATH=src python3 scripts/web_app.py
Then open:
    http://127.0.0.1:8000

Uses only the Python standard library (http.server + json) so no Flask, Streamlit,
or Node.js installation is required.
"""

from __future__ import annotations

import argparse
import json
import math
import pathlib
import sys
import urllib.parse
import webbrowser
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from typing import Any

REPO_ROOT = pathlib.Path(__file__).resolve().parents[1]
SRC_DIR = REPO_ROOT / "src"
if str(SRC_DIR) not in sys.path:
    sys.path.insert(0, str(SRC_DIR))

from vecu_adas.analysis import compute_validation_metrics
from vecu_adas.can import CAN_ID_SENSOR_PERCEPTION
from vecu_adas.plant import (
    AbsConfig,
    FourWheelSurface,
    HydraulicsConfig,
    VehicleParameters,
    WheelParams,
)
from vecu_adas.sim import (
    ClosedLoopSimulation,
    FaultConfig,
    LeadVehicleProfile,
    ScenarioConfig,
)

# ---------------------------------------------------------------------------
# Industry vehicle archetypes (all SI units; configurable academic baselines)
# ---------------------------------------------------------------------------
VEHICLE_PRESETS: dict[str, dict[str, Any]] = {
    "sedan": {
        "label": "Mid-Size Sedan (Baseline)",
        "mass_kg": 1500.0,
        "wheelbase_m": 2.70,
        "cg_height_m": 0.55,
        "front_weight_pct": 56.3,
        "drag_coefficient": 0.29,
        "frontal_area_m2": 2.20,
        "rolling_resistance_coeff": 0.011,
        "wheel_radius_m": 0.32,
        "wheel_inertia_kg_m2": 1.80,
    },
    "hatchback": {
        "label": "Compact Hatchback",
        "mass_kg": 1250.0,
        "wheelbase_m": 2.55,
        "cg_height_m": 0.52,
        "front_weight_pct": 60.0,
        "drag_coefficient": 0.30,
        "frontal_area_m2": 2.05,
        "rolling_resistance_coeff": 0.0105,
        "wheel_radius_m": 0.30,
        "wheel_inertia_kg_m2": 1.50,
    },
    "ev_suv": {
        "label": "Electric SUV",
        "mass_kg": 2250.0,
        "wheelbase_m": 2.90,
        "cg_height_m": 0.66,
        "front_weight_pct": 50.0,
        "drag_coefficient": 0.28,
        "frontal_area_m2": 2.65,
        "rolling_resistance_coeff": 0.010,
        "wheel_radius_m": 0.36,
        "wheel_inertia_kg_m2": 2.40,
    },
    "van": {
        "label": "Light Commercial Van",
        "mass_kg": 2800.0,
        "wheelbase_m": 3.20,
        "cg_height_m": 0.88,
        "front_weight_pct": 52.0,
        "drag_coefficient": 0.38,
        "frontal_area_m2": 3.40,
        "rolling_resistance_coeff": 0.012,
        "wheel_radius_m": 0.35,
        "wheel_inertia_kg_m2": 2.60,
    },
    "coupe": {
        "label": "Performance Coupe",
        "mass_kg": 1420.0,
        "wheelbase_m": 2.65,
        "cg_height_m": 0.45,
        "front_weight_pct": 51.0,
        "drag_coefficient": 0.26,
        "frontal_area_m2": 2.00,
        "rolling_resistance_coeff": 0.0115,
        "wheel_radius_m": 0.33,
        "wheel_inertia_kg_m2": 1.70,
    },
}

SCENARIO_PRESETS: dict[str, dict[str, Any]] = {
    "aeb_dry": {
        "label": "AEB Stop — Dry",
        "test_type": "aeb_stationary",
        "surface": "dry",
        "initial_speed_kmh": 64.8,
        "set_speed_kmh": 90.0,
        "lead_gap_m": 45.0,
        "lead_speed_kmh": 0.0,
        "grade_deg": 0.0,
        "duration_s": 8.0,
        "abs_enabled": True,
        "hydraulics_enabled": True,
        "radar_latency_ms": 40.0,
        "radar_dropout": False,
        "radar_bias_m": 0.0,
        "can_drop": False,
        "brake_efficiency_pct": 100.0,
    },
    "aeb_wet": {
        "label": "AEB Stop — Wet",
        "test_type": "aeb_stationary",
        "surface": "wet",
        "initial_speed_kmh": 64.8,
        "set_speed_kmh": 90.0,
        "lead_gap_m": 55.0,
        "lead_speed_kmh": 0.0,
        "grade_deg": 0.0,
        "duration_s": 9.0,
        "abs_enabled": True,
        "hydraulics_enabled": True,
        "radar_latency_ms": 40.0,
        "radar_dropout": False,
        "radar_bias_m": 0.0,
        "can_drop": False,
        "brake_efficiency_pct": 100.0,
    },
    "aeb_icy": {
        "label": "AEB Stop — Icy",
        "test_type": "aeb_stationary",
        "surface": "icy",
        "initial_speed_kmh": 43.2,
        "set_speed_kmh": 72.0,
        "lead_gap_m": 60.0,
        "lead_speed_kmh": 0.0,
        "grade_deg": 0.0,
        "duration_s": 12.0,
        "abs_enabled": True,
        "hydraulics_enabled": True,
        "radar_latency_ms": 40.0,
        "radar_dropout": False,
        "radar_bias_m": 0.0,
        "can_drop": False,
        "brake_efficiency_pct": 100.0,
    },
    "aeb_split_mu": {
        "label": "Split-μ Stop",
        "test_type": "aeb_stationary",
        "surface": "split_mu",
        "initial_speed_kmh": 57.6,
        "set_speed_kmh": 90.0,
        "lead_gap_m": 55.0,
        "lead_speed_kmh": 0.0,
        "grade_deg": 0.0,
        "duration_s": 9.0,
        "abs_enabled": True,
        "hydraulics_enabled": True,
        "radar_latency_ms": 40.0,
        "radar_dropout": False,
        "radar_bias_m": 0.0,
        "can_drop": False,
        "brake_efficiency_pct": 100.0,
    },
    "acc_follow": {
        "label": "ACC Lead Braking",
        "test_type": "acc_follow",
        "surface": "dry",
        "initial_speed_kmh": 79.2,
        "set_speed_kmh": 90.0,
        "lead_gap_m": 40.0,
        "lead_speed_kmh": 79.2,
        "grade_deg": 0.0,
        "duration_s": 14.0,
        "abs_enabled": True,
        "hydraulics_enabled": True,
        "radar_latency_ms": 40.0,
        "radar_dropout": False,
        "radar_bias_m": 0.0,
        "can_drop": False,
        "brake_efficiency_pct": 100.0,
    },
    "mountain_fade": {
        "label": "Mountain Brake Fade",
        "test_type": "acc_cruise",
        "surface": "dry",
        "initial_speed_kmh": 79.2,
        "set_speed_kmh": 72.0,
        "lead_gap_m": 60.0,
        "lead_speed_kmh": 0.0,
        "grade_deg": -7.0,
        "duration_s": 28.0,
        "abs_enabled": True,
        "hydraulics_enabled": True,
        "radar_latency_ms": 40.0,
        "radar_dropout": False,
        "radar_bias_m": 0.0,
        "can_drop": False,
        "brake_efficiency_pct": 100.0,
    },
    "radar_dropout": {
        "label": "Fault: Radar Blackout",
        "test_type": "aeb_stationary",
        "surface": "dry",
        "initial_speed_kmh": 57.6,
        "set_speed_kmh": 90.0,
        "lead_gap_m": 45.0,
        "lead_speed_kmh": 0.0,
        "grade_deg": 0.0,
        "duration_s": 8.0,
        "abs_enabled": True,
        "hydraulics_enabled": True,
        "radar_latency_ms": 40.0,
        "radar_dropout": True,
        "radar_bias_m": 0.0,
        "can_drop": False,
        "brake_efficiency_pct": 100.0,
    },
    "brake_wear": {
        "label": "Fault: 65% Brakes",
        "test_type": "aeb_stationary",
        "surface": "dry",
        "initial_speed_kmh": 57.6,
        "set_speed_kmh": 90.0,
        "lead_gap_m": 55.0,
        "lead_speed_kmh": 0.0,
        "grade_deg": 0.0,
        "duration_s": 9.0,
        "abs_enabled": True,
        "hydraulics_enabled": True,
        "radar_latency_ms": 40.0,
        "radar_dropout": False,
        "radar_bias_m": 0.0,
        "can_drop": False,
        "brake_efficiency_pct": 65.0,
    },
}

SURFACE_MU = {"dry": 0.95, "wet": 0.60, "icy": 0.20, "split_mu": 0.575}


def _clamp(val: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, float(val)))


def _build_vehicle(payload: dict[str, Any]) -> tuple[VehicleParameters, WheelParams, float]:
    mass = _clamp(payload.get("mass_kg", 1500.0), 500.0, 12000.0)
    wheelbase = _clamp(payload.get("wheelbase_m", 2.70), 1.8, 6.0)
    h_cg = _clamp(payload.get("cg_height_m", 0.55), 0.25, 2.0)
    front_pct = _clamp(payload.get("front_weight_pct", 56.3), 30.0, 75.0)
    # Static front load fraction = l_r / L  =>  l_r = L * f_front, l_f = L - l_r
    l_r = wheelbase * (front_pct / 100.0)
    l_f = wheelbase - l_r
    cd = _clamp(payload.get("drag_coefficient", 0.29), 0.15, 1.2)
    area = _clamp(payload.get("frontal_area_m2", 2.20), 1.0, 10.0)
    crr = _clamp(payload.get("rolling_resistance_coeff", 0.011), 0.004, 0.04)
    radius = _clamp(payload.get("wheel_radius_m", 0.32), 0.20, 0.60)
    inertia = _clamp(payload.get("wheel_inertia_kg_m2", 1.80), 0.5, 10.0)

    params = VehicleParameters(
        mass_kg=mass,
        drag_coefficient=cd,
        frontal_area_m2=area,
        rolling_resistance_coeff=crr,
        wheelbase_m=wheelbase,
        cg_height_m=h_cg,
        cg_to_front_axle_m=l_f,
        cg_to_rear_axle_m=l_r,
    )
    wparams = WheelParams(moment_of_inertia_kg_m2=inertia, radius_m=radius)
    return params, wparams, front_pct


def run_simulation_payload(req: dict[str, Any]) -> dict[str, Any]:
    """Execute one real closed-loop SIL run and return JSON-serializable results."""
    veh_req = req.get("vehicle", {})
    sc_req = req.get("scenario", {})

    params, wparams, front_pct = _build_vehicle(veh_req)

    test_type = str(sc_req.get("test_type", "aeb_stationary"))
    surface_key = str(sc_req.get("surface", "dry"))
    if surface_key not in SURFACE_MU:
        surface_key = "dry"
    surfaces = (
        FourWheelSurface.split_mu("dry", "icy")
        if surface_key == "split_mu"
        else FourWheelSurface.uniform(surface_key)
    )

    v0_mps = _clamp(sc_req.get("initial_speed_kmh", 64.8), 5.0, 160.0) / 3.6
    set_v_mps = _clamp(sc_req.get("set_speed_kmh", 90.0), 10.0, 160.0) / 3.6
    lead_gap = _clamp(sc_req.get("lead_gap_m", 45.0), 10.0, 150.0)
    lead_v_mps = _clamp(sc_req.get("lead_speed_kmh", 0.0), 0.0, 140.0) / 3.6
    grade_deg = _clamp(sc_req.get("grade_deg", 0.0), -12.0, 12.0)
    duration_s = _clamp(sc_req.get("duration_s", 9.0), 3.0, 40.0)

    abs_on = bool(sc_req.get("abs_enabled", True))
    hyd_on = bool(sc_req.get("hydraulics_enabled", True))
    radar_lat_s = _clamp(sc_req.get("radar_latency_ms", 40.0), 0.0, 200.0) / 1000.0
    radar_drop = bool(sc_req.get("radar_dropout", False))
    radar_bias = _clamp(sc_req.get("radar_bias_m", 0.0), -10.0, 15.0)
    can_drop = bool(sc_req.get("can_drop", False))
    brake_eff = _clamp(sc_req.get("brake_efficiency_pct", 100.0), 20.0, 100.0) / 100.0

    if test_type == "aeb_stationary":
        acc_enabled = False
        lead = LeadVehicleProfile(initial_gap_m=lead_gap, initial_speed_mps=0.0)
    elif test_type == "acc_follow":
        acc_enabled = True
        lead = LeadVehicleProfile(
            initial_gap_m=lead_gap,
            initial_speed_mps=lead_v_mps,
            brake_start_s=2.0,
            brake_decel_mps2=3.0,
            brake_duration_s=4.0,
        )
    else:
        acc_enabled = True
        lead = None

    faults = FaultConfig(
        radar_dropout_window_s=(1.0, 1.35) if radar_drop else None,
        radar_range_bias_m=radar_bias,
        radar_bias_window_s=(0.5, duration_s) if abs(radar_bias) > 1e-6 else None,
        can_drop_window_s=(0.8, 1.15) if can_drop else None,
        can_drop_ids=(CAN_ID_SENSOR_PERCEPTION,) if can_drop else (),
        brake_efficiency_fault=brake_eff,
        brake_fault_window_s=(0.0, duration_s) if brake_eff < 0.999 else None,
    )

    scenario = ScenarioConfig(
        name=f"interactive_{test_type}_{surface_key}",
        duration_s=duration_s,
        initial_ego_speed_mps=v0_mps,
        acc_enabled=acc_enabled,
        acc_set_speed_mps=set_v_mps,
        road_grade_rad=math.radians(grade_deg),
        surfaces=surfaces,
        abs_config=AbsConfig() if abs_on else None,
        hydraulics_config=HydraulicsConfig() if hyd_on else None,
        lead=lead,
        faults=faults,
        radar_latency_s=radar_lat_s,
    )

    res = ClosedLoopSimulation(
        scenario, vehicle_params=params, wheel_params=wparams
    ).run()
    m = compute_validation_metrics(
        res, acc_set_speed_mps=set_v_mps if test_type == "acc_cruise" else None
    )

    # Physics reference stopping distance for comparison (flat, peak mu)
    mu_ref = SURFACE_MU[surface_key]
    ideal_stop_m = (v0_mps * v0_mps) / (2.0 * mu_ref * 9.81)
    # Static load transfer factor at -8 m/s^2 for insight
    dn_8 = (params.mass_kg * params.cg_height_m / params.wheelbase_m) * 8.0
    nr_static = params.mass_kg * 9.81 * (params.cg_to_front_axle_m / params.wheelbase_m)
    nr_brake_pct = max(0.0, 100.0 * (nr_static - dn_8) / (params.mass_kg * 9.81))

    # Impact speed (first step crossing range <= 0, if any)
    impact_speed_kmh: float | None = None
    if m.collision:
        for row in res.logs:
            if row.true_range_m is not None and row.true_range_m <= 0.0:
                impact_speed_kmh = row.ego_speed_mps * 3.6
                break

    # Smart plain-English + engineering insights
    insights: list[str] = []
    if m.collision and impact_speed_kmh is not None:
        v0_kmh = v0_mps * 3.6
        red_pct = max(0.0, 100.0 * (1.0 - impact_speed_kmh / max(v0_kmh, 0.1)))
        verdict = "COLLISION"
        headline = (
            f"Impact at {impact_speed_kmh:.1f} km/h — AEB reduced speed by {red_pct:.0f}% "
            f"(from {v0_kmh:.1f} km/h)."
        )
        insights.append(
            f"Physics floor on {surface_key.replace('_', '-')} road (μ≈{mu_ref:.2f}): "
            f"ideal peak-grip stopping distance is {ideal_stop_m:.1f} m from {v0_kmh:.1f} km/h."
        )
    elif test_type == "aeb_stationary":
        verdict = "PASS"
        headline = (
            f"Safe stop! Vehicle stopped with {m.min_range_m:.2f} m clearance "
            f"before the obstacle."
        )
        insights.append(
            f"Stopping distance used: {m.stopping_distance_m or 0.0:.1f} m "
            f"(ideal μ={mu_ref:.2f} floor: {ideal_stop_m:.1f} m)."
        )
    else:
        verdict = "PASS"
        gap_txt = f" Minimum gap maintained: {m.min_range_m:.2f} m." if m.min_range_m is not None else ""
        headline = f"Test completed safely — final speed {m.final_ego_speed_mps * 3.6:.1f} km/h.{gap_txt}"

    if m.peak_disc_temp_c is not None and m.peak_disc_temp_c >= 150.0:
        loss_pct = 100.0 * (1.0 - (m.min_fade_factor or 1.0))
        insights.append(
            f"Thermal fade engaged: rotor reached {m.peak_disc_temp_c:.0f} °C "
            f"(>150 °C onset), cutting brake torque by up to {loss_pct:.1f}%."
        )
    if params.cg_height_m >= 0.65:
        insights.append(
            f"High CG ({params.cg_height_m:.2f} m) transfers {dn_8:.0f} N forward at 8 m/s², "
            f"leaving only {nr_brake_pct:.1f}% total weight on the rear axle."
        )
    if surface_key == "split_mu":
        insights.append(
            "Split-μ road limits deceleration to ~5.6 m/s² average; note this 1-DOF model "
            "omits yaw pull (steering compensation would be needed on a real car)."
        )
    if m.abs_active_fraction > 0.05:
        insights.append(
            f"Low-level ABS actively modulated brake slip for {100.0 * m.abs_active_fraction:.1f}% "
            f"of the run to prevent wheel lock-up."
        )
    if not abs_on and m.locked_wheel_fraction > 0.02:
        insights.append(
            f"ABS disabled: wheel lock-up occurred for {100.0 * m.locked_wheel_fraction:.1f}% "
            f"of the run (tyre dropped toward sliding μ)."
        )
    if radar_drop:
        insights.append(
            "Radar blackout injected (1.00–1.35 s): the 2D Kalman filter coasted the target track."
        )
    if can_drop:
        insights.append(
            f"CAN frame drop injected: {100.0 * m.can_drop_rate:.1f}% of bus frames dropped."
        )
    if brake_eff < 0.999:
        insights.append(
            f"Degraded brake actuator ({100.0 * brake_eff:.0f}% efficiency) triggered Actuation ECU degraded mode."
        )

    # Downsample to <= 320 points for fast animation & crisp SVG plots
    n = len(res.logs)
    stride = max(1, n // 300)
    sampled = res.logs[::stride]
    if sampled[-1] is not res.logs[-1]:
        sampled.append(res.logs[-1])

    series = {
        "t": [round(r.time_s, 3) for r in sampled],
        "ego_pos": [round(r.ego_pos_m, 2) for r in sampled],
        "lead_pos": [None if r.lead_pos_m is None else round(r.lead_pos_m, 2) for r in sampled],
        "ego_v_kmh": [round(r.ego_speed_mps * 3.6, 2) for r in sampled],
        "ego_a": [round(r.ego_accel_mps2, 2) for r in sampled],
        "true_range": [None if r.true_range_m is None else round(r.true_range_m, 2) for r in sampled],
        "raw_range": [None if r.raw_range_m is None else round(r.raw_range_m, 2) for r in sampled],
        "filt_range": [None if r.filtered_range_m is None else round(r.filtered_range_m, 2) for r in sampled],
        "brake_nm": [round(r.brake_torque_nm, 1) for r in sampled],
        "drive_nm": [round(r.drive_torque_nm, 1) for r in sampled],
        "disc_temp": [None if r.max_disc_temp_c is None else round(r.max_disc_temp_c, 1) for r in sampled],
        "fade": [None if r.min_fade_factor is None else round(r.min_fade_factor, 3) for r in sampled],
        "mode": [r.adas_mode for r in sampled],
        "abs": [bool(r.abs_active) for r in sampled],
        "locked": [bool(r.wheel_locked) for r in sampled],
        "warn": [bool(r.collision_warning) for r in sampled],
        "aeb": [bool(r.aeb_active) for r in sampled],
        "dropout": [bool(r.radar_dropout_active) for r in sampled],
        "degraded": [bool(r.degraded_mode) for r in sampled],
    }

    return {
        "verdict": verdict,
        "headline": headline,
        "insights": insights,
        "vehicle_summary": {
            "mass_kg": round(params.mass_kg, 1),
            "wheelbase_m": round(params.wheelbase_m, 2),
            "cg_height_m": round(params.cg_height_m, 2),
            "front_weight_pct": round(front_pct, 1),
            "aero_drag_factor": round(params.aero_drag_factor, 4),
            "wheel_radius_m": round(wparams.radius_m, 3),
        },
        "scenario_meta": {
            "surface": surface_key,
            "grade_deg": grade_deg,
            "test_type": test_type,
            "duration_s": duration_s,
            "has_lead": lead is not None,
        },
        "metrics": {
            "collision": m.collision,
            "impact_speed_kmh": None if impact_speed_kmh is None else round(impact_speed_kmh, 2),
            "min_range_m": None if m.min_range_m is None else round(m.min_range_m, 2),
            "stopping_distance_m": None if m.stopping_distance_m is None else round(m.stopping_distance_m, 2),
            "ideal_stop_m": round(ideal_stop_m, 2),
            "final_speed_kmh": round(m.final_ego_speed_mps * 3.6, 2),
            "max_decel_mps2": round(m.max_decel_mps2, 2),
            "peak_disc_temp_c": None if m.peak_disc_temp_c is None else round(m.peak_disc_temp_c, 1),
            "min_fade_factor": None if m.min_fade_factor is None else round(m.min_fade_factor, 3),
            "abs_active_pct": round(100.0 * m.abs_active_fraction, 1),
            "locked_pct": round(100.0 * m.locked_wheel_fraction, 1),
            "aeb_triggered": m.aeb_triggered,
            "degraded_triggered": m.degraded_triggered,
            "can_drop_pct": round(100.0 * m.can_drop_rate, 1),
            "can_util_pct": round(100.0 * m.can_utilization, 1),
            "can_latency_ms": round(m.can_avg_latency_ms, 3),
            "adas_p95_us": round(m.adas_timing.p95_us, 1),
            "sensor_p95_us": round(m.sensor_timing.p95_us, 1),
            "actuation_p95_us": round(m.actuation_timing.p95_us, 1),
        },
        "series": series,
    }


DASHBOARD_HTML = r"""<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8"/>
<meta name="viewport" content="width=device-width, initial-scale=1"/>
<title>VECU-ADAS | Interactive SIL Workbench</title>
<style>
  :root {
    --bg: #0b1120;
    --panel: #111827;
    --card: #162033;
    --border: #26354d;
    --text: #e2e8f0;
    --muted: #94a3b8;
    --accent: #3b82f6;
    --pass: #10b981;
    --warn: #f59e0b;
    --fail: #ef4444;
  }
  * { box-sizing: border-box; }
  body {
    margin: 0; font-family: system-ui, -apple-system, "Segoe UI", sans-serif;
    background: var(--bg); color: var(--text); font-size: 13px;
  }
  header {
    display: flex; align-items: center; justify-content: space-between;
    padding: 12px 20px; background: #0f172a; border-bottom: 1px solid var(--border);
  }
  header h1 { margin: 0; font-size: 17px; letter-spacing: 0.3px; }
  header .sub { color: var(--muted); font-size: 11px; }
  .badge-academic {
    font-size: 11px; padding: 4px 10px; border-radius: 999px;
    background: #1e293b; border: 1px solid var(--border); color: #93c5fd;
  }
  .layout {
    display: grid; grid-template-columns: 330px 1fr; gap: 14px;
    padding: 14px; max-width: 1480px; margin: 0 auto;
  }
  @media (max-width: 980px) { .layout { grid-template-columns: 1fr; } }
  .panel {
    background: var(--panel); border: 1px solid var(--border);
    border-radius: 10px; padding: 14px;
  }
  .section-title {
    font-size: 11px; text-transform: uppercase; letter-spacing: 0.8px;
    color: #93c5fd; margin: 12px 0 6px; font-weight: 700;
  }
  .section-title:first-child { margin-top: 0; }
  label { display: block; font-size: 11.5px; color: var(--muted); margin: 6px 0 2px; }
  select, input[type="number"] {
    width: 100%; background: var(--card); color: var(--text);
    border: 1px solid var(--border); border-radius: 6px; padding: 6px 8px;
    font-size: 12.5px;
  }
  input[type="range"] { width: 100%; accent-color: var(--accent); }
  .grid2 { display: grid; grid-template-columns: 1fr 1fr; gap: 8px; }
  .presets { display: flex; flex-wrap: wrap; gap: 5px; margin-bottom: 6px; }
  .chip {
    background: var(--card); border: 1px solid var(--border); color: var(--text);
    padding: 4px 8px; border-radius: 6px; font-size: 11px; cursor: pointer;
  }
  .chip:hover { border-color: var(--accent); background: #1e2d4a; }
  .toggles { display: grid; grid-template-columns: 1fr 1fr; gap: 6px; margin-top: 6px; }
  .tog {
    display: flex; align-items: center; gap: 6px; font-size: 11.5px;
    background: var(--card); padding: 5px 8px; border-radius: 6px; border: 1px solid var(--border);
    cursor: pointer; color: var(--text); margin: 0;
  }
  .btn-row { display: flex; gap: 8px; margin-top: 12px; }
  button.primary {
    flex: 1; background: var(--accent); color: white; border: none;
    padding: 10px 14px; border-radius: 8px; font-weight: 700; font-size: 13.5px; cursor: pointer;
  }
  button.primary:hover { background: #2563eb; }
  button.primary:disabled { opacity: 0.6; cursor: wait; }
  button.secondary {
    background: var(--card); color: var(--text); border: 1px solid var(--border);
    padding: 8px 11px; border-radius: 8px; font-size: 12px; cursor: pointer;
  }
  button.secondary:hover { border-color: var(--accent); }
  .verdict {
    padding: 12px 16px; border-radius: 10px; border: 1px solid var(--border);
    background: var(--card); margin-bottom: 12px;
  }
  .verdict.PASS { border-left: 5px solid var(--pass); background: #0b241d; }
  .verdict.COLLISION { border-left: 5px solid var(--fail); background: #291216; }
  .verdict-title { font-size: 15px; font-weight: 700; margin-bottom: 4px; }
  .verdict.PASS .verdict-title { color: #34d399; }
  .verdict.COLLISION .verdict-title { color: #f87171; }
  .insights { margin: 6px 0 0 16px; padding: 0; color: #cbd5e1; font-size: 12px; }
  .insights li { margin-bottom: 2px; }
  .kpis {
    display: grid; grid-template-columns: repeat(6, 1fr); gap: 8px; margin-bottom: 12px;
  }
  @media (max-width: 1200px) { .kpis { grid-template-columns: repeat(3, 1fr); } }
  .kpi {
    background: var(--card); border: 1px solid var(--border);
    border-radius: 8px; padding: 9px 10px;
  }
  .kpi .k-label { font-size: 10.5px; color: var(--muted); text-transform: uppercase; }
  .kpi .k-val { font-size: 17px; font-weight: 700; margin-top: 2px; }
  .kpi .k-sub { font-size: 10px; color: var(--muted); }
  .track-box {
    background: var(--card); border: 1px solid var(--border);
    border-radius: 10px; padding: 10px 12px; margin-bottom: 12px;
  }
  .replay-bar {
    display: flex; align-items: center; gap: 10px; margin-top: 8px;
  }
  .pills { display: flex; flex-wrap: wrap; gap: 6px; margin-left: auto; }
  .pill {
    font-size: 10.5px; font-weight: 700; padding: 3px 8px; border-radius: 999px;
    background: #1e293b; color: #64748b; border: 1px solid var(--border);
  }
  .pill.on-green { background: #064e3b; color: #6ee7b7; border-color: #10b981; }
  .pill.on-amber { background: #451a03; color: #fcd34d; border-color: #f59e0b; }
  .pill.on-red { background: #450a0a; color: #fca5a5; border-color: #ef4444; }
  .pill.on-blue { background: #172554; color: #93c5fd; border-color: #3b82f6; }
  .charts { display: grid; grid-template-columns: 1fr 1fr; gap: 10px; margin-bottom: 12px; }
  @media (max-width: 900px) { .charts { grid-template-columns: 1fr; } }
  .chart-card {
    background: var(--card); border: 1px solid var(--border);
    border-radius: 8px; padding: 8px 10px;
  }
  .chart-title { font-size: 11.5px; font-weight: 600; color: #cbd5e1; margin-bottom: 4px; }
  table.cmp { width: 100%; border-collapse: collapse; font-size: 12px; margin-top: 6px; }
  table.cmp th, table.cmp td {
    border: 1px solid var(--border); padding: 5px 8px; text-align: left;
  }
  table.cmp th { background: #0f172a; color: #93c5fd; }
  footer {
    text-align: center; color: var(--muted); font-size: 11px;
    padding: 10px; border-top: 1px solid var(--border); margin-top: 10px;
  }
  .val-tag { float: right; color: #93c5fd; font-weight: 600; }
</style>
</head>
<body>
<header>
  <div>
    <h1>VECU-ADAS &middot; Interactive SIL Workbench</h1>
    <div class="sub">Mechanical-First Vehicle Dynamics &middot; 4-Wheel ABS &middot; Hydraulics/Thermal Fade &middot; Radar/Kalman &middot; ACC/AEB &middot; Virtual CAN</div>
  </div>
  <div class="badge-academic">Academic SIL Simulator &middot; Not ISO 26262 Certified</div>
</header>

<div class="layout">
  <!-- LEFT CONTROL PANEL -->
  <div class="panel">
    <div class="section-title">1. Quick Industry Scenarios</div>
    <div class="presets" id="scenarioPresets"></div>

    <div class="section-title">2. Choose Vehicle</div>
    <label>Vehicle Archetype</label>
    <select id="vehPreset"></select>
    <div class="grid2">
      <div><label>Mass (kg)</label><input id="mass_kg" type="number" step="50" min="500" max="12000"/></div>
      <div><label>Wheelbase (m)</label><input id="wheelbase_m" type="number" step="0.05" min="1.8" max="6"/></div>
      <div><label>CG Height (m)</label><input id="cg_height_m" type="number" step="0.02" min="0.25" max="2"/></div>
      <div><label>Front Wt (%)</label><input id="front_weight_pct" type="number" step="0.5" min="30" max="75"/></div>
      <div><label>Drag Cd</label><input id="drag_coefficient" type="number" step="0.01" min="0.15" max="1.2"/></div>
      <div><label>Frontal Area (m&sup2;)</label><input id="frontal_area_m2" type="number" step="0.05" min="1" max="10"/></div>
      <div><label>Tyre Crr</label><input id="rolling_resistance_coeff" type="number" step="0.001" min="0.004" max="0.04"/></div>
      <div><label>Wheel Radius (m)</label><input id="wheel_radius_m" type="number" step="0.01" min="0.2" max="0.6"/></div>
    </div>

    <div class="section-title">3. Road &amp; Test Conditions</div>
    <div class="grid2">
      <div>
        <label>Test Type</label>
        <select id="test_type">
          <option value="aeb_stationary">AEB (Stationary Car)</option>
          <option value="acc_follow">ACC (Braking Lead)</option>
          <option value="acc_cruise">ACC (Open Road)</option>
        </select>
      </div>
      <div>
        <label>Road Surface</label>
        <select id="surface">
          <option value="dry">Dry Asphalt (&mu;=0.95)</option>
          <option value="wet">Wet Asphalt (&mu;=0.60)</option>
          <option value="icy">Icy Road (&mu;=0.20)</option>
          <option value="split_mu">Split-&mu; (Dry L / Icy R)</option>
        </select>
      </div>
    </div>
    <label>Initial Speed <span class="val-tag" id="lbl_speed">65 km/h</span></label>
    <input id="initial_speed_kmh" type="range" min="15" max="130" step="1" value="65"/>
    <label>Target Gap <span class="val-tag" id="lbl_gap">45 m</span></label>
    <input id="lead_gap_m" type="range" min="15" max="120" step="1" value="45"/>
    <label>Road Grade <span class="val-tag" id="lbl_grade">0.0&deg;</span></label>
    <input id="grade_deg" type="range" min="-10" max="10" step="0.5" value="0"/>
    <div class="grid2">
      <div><label>ACC Set (km/h)</label><input id="set_speed_kmh" type="number" min="20" max="140" value="90"/></div>
      <div><label>Duration (s)</label><input id="duration_s" type="number" min="3" max="40" value="9"/></div>
    </div>

    <div class="section-title">4. Subsystems &amp; Fault Injection</div>
    <div class="toggles">
      <label class="tog"><input type="checkbox" id="abs_enabled" checked/> ABS Active</label>
      <label class="tog"><input type="checkbox" id="hydraulics_enabled" checked/> Hydraulics/Fade</label>
      <label class="tog"><input type="checkbox" id="radar_dropout"/> Radar Blackout</label>
      <label class="tog"><input type="checkbox" id="can_drop"/> CAN Frame Drop</label>
    </div>
    <div class="grid2">
      <div><label>Radar Bias (m)</label><input id="radar_bias_m" type="number" step="0.5" min="-5" max="12" value="0"/></div>
      <div><label>Brake Health (%)</label><input id="brake_efficiency_pct" type="number" step="5" min="30" max="100" value="100"/></div>
    </div>
    <label>Radar Latency <span class="val-tag" id="lbl_lat">40 ms</span></label>
    <input id="radar_latency_ms" type="range" min="0" max="160" step="10" value="40"/>

    <div class="btn-row">
      <button class="primary" id="runBtn">&#9654; Run Simulation</button>
    </div>
    <div class="btn-row">
      <button class="secondary" id="saveBaseBtn" style="flex:1;">Save as Baseline</button>
      <button class="secondary" id="csvBtn" style="flex:1;">Export CSV</button>
    </div>
  </div>

  <!-- RIGHT RESULTS DASHBOARD -->
  <div>
    <div id="verdictBox" class="verdict">
      <div class="verdict-title">Loading workbench...</div>
      <ul class="insights" id="insightList"></ul>
    </div>

    <div class="kpis" id="kpiGrid"></div>

    <div class="track-box">
      <svg id="trackSvg" viewBox="0 0 900 128" width="100%" style="display:block;border-radius:6px;background:#0f172a;"></svg>
      <div class="replay-bar">
        <button class="secondary" id="playBtn">&#9654; Play</button>
        <input id="scrub" type="range" min="0" max="100" value="0" style="flex:1;"/>
        <span id="timeReadout" style="min-width:95px;color:var(--muted);font-variant-numeric:tabular-nums;">t = 0.00 s</span>
        <div class="pills" id="statusPills"></div>
      </div>
    </div>

    <div class="charts">
      <div class="chart-card"><div class="chart-title">Ego Speed (km/h)</div><svg id="chartSpeed" viewBox="0 0 420 155" width="100%"></svg></div>
      <div class="chart-card"><div class="chart-title">Range: True vs Raw Radar vs Kalman (m)</div><svg id="chartRange" viewBox="0 0 420 155" width="100%"></svg></div>
      <div class="chart-card"><div class="chart-title">Total Brake Torque (N&middot;m) &amp; Disc Temp (&deg;C, dashed)</div><svg id="chartBrake" viewBox="0 0 420 155" width="100%"></svg></div>
      <div class="chart-card"><div class="chart-title">Longitudinal Acceleration (m/s&sup2;)</div><svg id="chartAccel" viewBox="0 0 420 155" width="100%"></svg></div>
    </div>

    <div class="panel" id="comparePanel" style="display:none;">
      <div class="section-title" style="margin-top:0;">Baseline vs Current Comparison</div>
      <table class="cmp" id="compareTable"></table>
    </div>
  </div>
</div>

<footer>
  VECU-ADAS Educational Software-in-the-Loop Workbench &middot; Pure Python physics backend (no mock data) &middot; Not certified for ISO 26262 or production road use.
</footer>

<script>
let VEHICLES = {};
let SCENARIOS = {};
let LAST_DATA = null;
let BASELINE = null;
let playTimer = null;
let frameIdx = 0;

const $ = id => document.getElementById(id);

function applyVehiclePreset(key) {
  const v = VEHICLES[key];
  if (!v) return;
  ["mass_kg","wheelbase_m","cg_height_m","front_weight_pct","drag_coefficient","frontal_area_m2","rolling_resistance_coeff","wheel_radius_m"]
    .forEach(k => { $(k).value = v[k]; });
}

function applyScenarioPreset(key) {
  const s = SCENARIOS[key];
  if (!s) return;
  $("test_type").value = s.test_type;
  $("surface").value = s.surface;
  $("initial_speed_kmh").value = Math.round(s.initial_speed_kmh);
  $("set_speed_kmh").value = Math.round(s.set_speed_kmh);
  $("lead_gap_m").value = Math.round(s.lead_gap_m);
  $("grade_deg").value = s.grade_deg;
  $("duration_s").value = s.duration_s;
  $("abs_enabled").checked = s.abs_enabled;
  $("hydraulics_enabled").checked = s.hydraulics_enabled;
  $("radar_latency_ms").value = s.radar_latency_ms;
  $("radar_dropout").checked = s.radar_dropout;
  $("radar_bias_m").value = s.radar_bias_m;
  $("can_drop").checked = s.can_drop;
  $("brake_efficiency_pct").value = s.brake_efficiency_pct;
  syncLabels();
  runSim();
}

function syncLabels() {
  $("lbl_speed").textContent = $("initial_speed_kmh").value + " km/h";
  $("lbl_gap").textContent = $("lead_gap_m").value + " m";
  $("lbl_grade").textContent = parseFloat($("grade_deg").value).toFixed(1) + "\u00b0";
  $("lbl_lat").textContent = $("radar_latency_ms").value + " ms";
}

["initial_speed_kmh","lead_gap_m","grade_deg","radar_latency_ms"].forEach(id => {
  $(id).addEventListener("input", syncLabels);
});

function gatherPayload() {
  const vk = $("vehPreset").value;
  const inertia = VEHICLES[vk] ? VEHICLES[vk].wheel_inertia_kg_m2 : 1.8;
  return {
    vehicle_key: vk,
    vehicle: {
      mass_kg: parseFloat($("mass_kg").value),
      wheelbase_m: parseFloat($("wheelbase_m").value),
      cg_height_m: parseFloat($("cg_height_m").value),
      front_weight_pct: parseFloat($("front_weight_pct").value),
      drag_coefficient: parseFloat($("drag_coefficient").value),
      frontal_area_m2: parseFloat($("frontal_area_m2").value),
      rolling_resistance_coeff: parseFloat($("rolling_resistance_coeff").value),
      wheel_radius_m: parseFloat($("wheel_radius_m").value),
      wheel_inertia_kg_m2: inertia,
    },
    scenario: {
      test_type: $("test_type").value,
      surface: $("surface").value,
      initial_speed_kmh: parseFloat($("initial_speed_kmh").value),
      set_speed_kmh: parseFloat($("set_speed_kmh").value),
      lead_gap_m: parseFloat($("lead_gap_m").value),
      lead_speed_kmh: $("test_type").value === "acc_follow" ? parseFloat($("initial_speed_kmh").value) : 0,
      grade_deg: parseFloat($("grade_deg").value),
      duration_s: parseFloat($("duration_s").value),
      abs_enabled: $("abs_enabled").checked,
      hydraulics_enabled: $("hydraulics_enabled").checked,
      radar_latency_ms: parseFloat($("radar_latency_ms").value),
      radar_dropout: $("radar_dropout").checked,
      radar_bias_m: parseFloat($("radar_bias_m").value),
      can_drop: $("can_drop").checked,
      brake_efficiency_pct: parseFloat($("brake_efficiency_pct").value),
    }
  };
}

async function runSim() {
  stopPlay();
  const btn = $("runBtn");
  btn.disabled = true;
  btn.textContent = "Simulating...";
  try {
    const resp = await fetch("/api/simulate", {
      method: "POST",
      headers: {"Content-Type": "application/json"},
      body: JSON.stringify(gatherPayload()),
    });
    const data = await resp.json();
    if (data.error) { alert("Simulation error: " + data.error); return; }
    LAST_DATA = data;
    renderDashboard(data);
    if (BASELINE) renderCompare();
  } catch (e) {
    alert("Failed to contact backend: " + e);
  } finally {
    btn.disabled = false;
    btn.innerHTML = "&#9654; Run Simulation";
  }
}

function renderDashboard(d) {
  const m = d.metrics;
  const vb = $("verdictBox");
  vb.className = "verdict " + d.verdict;
  vb.querySelector(".verdict-title").textContent = (d.verdict === "PASS" ? "PASS \u2014 " : "COLLISION \u2014 ") + d.headline;
  $("insightList").innerHTML = d.insights.map(x => `<li>${x}</li>`).join("");

  const kpis = [
    ["Outcome", m.collision ? "IMPACT" : "SAFE STOP", m.collision ? `${m.impact_speed_kmh} km/h` : "No contact"],
    ["Min Gap / Stop", m.min_range_m !== null ? `${m.min_range_m} m` : "Open road", m.stopping_distance_m !== null ? `Stop @ ${m.stopping_distance_m} m` : `Floor ${m.ideal_stop_m} m`],
    ["Peak Decel", `${m.max_decel_mps2} m/s\u00b2`, `${(m.max_decel_mps2 / 9.81).toFixed(2)} g`],
    ["Peak Disc Temp", m.peak_disc_temp_c !== null ? `${m.peak_disc_temp_c} \u00b0C` : "Off", m.min_fade_factor !== null ? `Min fade ${(m.min_fade_factor*100).toFixed(0)}%` : "Ideal"],
    ["ABS / Lock", `${m.abs_active_pct}%`, `Locked: ${m.locked_pct}%`],
    ["CAN / ADAS p95", `${m.can_util_pct}% bus`, `${m.adas_p95_us} \u00b5s`],
  ];
  $("kpiGrid").innerHTML = kpis.map(([l,v,s]) =>
    `<div class="kpi"><div class="k-label">${l}</div><div class="k-val">${v}</div><div class="k-sub">${s}</div></div>`
  ).join("");

  const t = d.series.t;
  drawLineChart("chartSpeed", t, [{data: d.series.ego_v_kmh, color: "#3b82f6", label: "km/h"}]);
  drawLineChart("chartRange", t, [
    {data: d.series.true_range, color: "#10b981", label: "True"},
    {data: d.series.raw_range, color: "#64748b", label: "Raw", dots: true},
    {data: d.series.filt_range, color: "#f59e0b", label: "Kalman", dash: "4,3"},
  ]);
  drawDualChart("chartBrake", t, d.series.brake_nm, "#ef4444", d.series.disc_temp, "#c084fc", 150);
  drawLineChart("chartAccel", t, [{data: d.series.ego_a, color: "#38bdf8", label: "m/s\u00b2"}]);

  $("scrub").max = Math.max(0, t.length - 1);
  frameIdx = 0;
  $("scrub").value = 0;
  renderFrame(0);
}

function drawLineChart(svgId, xs, seriesList) {
  const svg = $(svgId);
  const W = 420, H = 155, padL = 38, padR = 10, padT = 10, padB = 22;
  const allY = [];
  seriesList.forEach(s => s.data.forEach(v => { if (v !== null && isFinite(v)) allY.push(v); }));
  if (!allY.length) {
    svg.innerHTML = `<text x="210" y="80" text-anchor="middle" fill="#64748b" font-size="11">No target data in this scenario</text>`;
    return;
  }
  let yMin = Math.min(...allY), yMax = Math.max(...allY);
  if (Math.abs(yMax - yMin) < 1e-3) { yMin -= 1; yMax += 1; }
  const xMin = xs[0], xMax = xs[xs.length - 1] || 1;
  const px = x => padL + (x - xMin) / (xMax - xMin || 1) * (W - padL - padR);
  const py = y => H - padB - (y - yMin) / (yMax - yMin || 1) * (H - padT - padB);

  let out = `<line x1="${padL}" y1="${padT}" x2="${padL}" y2="${H-padB}" stroke="#334155"/>`;
  out += `<line x1="${padL}" y1="${H-padB}" x2="${W-padR}" y2="${H-padB}" stroke="#334155"/>`;
  for (let i = 0; i <= 3; i++) {
    const val = yMin + (yMax - yMin) * (i / 3);
    const yy = py(val);
    out += `<line x1="${padL}" y1="${yy}" x2="${W-padR}" y2="${yy}" stroke="#1e293b"/>`;
    out += `<text x="${padL-4}" y="${yy+3}" text-anchor="end" fill="#64748b" font-size="9">${val.toFixed(1)}</text>`;
  }
  out += `<text x="${padL}" y="${H-6}" fill="#64748b" font-size="9">${xMin.toFixed(1)}s</text>`;
  out += `<text x="${W-padR}" y="${H-6}" text-anchor="end" fill="#64748b" font-size="9">${xMax.toFixed(1)}s</text>`;

  seriesList.forEach(s => {
    if (s.dots) {
      s.data.forEach((v, idx) => {
        if (v !== null) out += `<circle cx="${px(xs[idx])}" cy="${py(v)}" r="1.4" fill="${s.color}" opacity="0.65"/>`;
      });
    } else {
      let pts = [];
      let flush = () => {
        if (pts.length > 1) {
          out += `<polyline fill="none" stroke="${s.color}" stroke-width="1.8" ${s.dash ? `stroke-dasharray="${s.dash}"` : ""} points="${pts.join(" ")}"/>`;
        }
        pts = [];
      };
      s.data.forEach((v, idx) => { if (v === null) flush(); else pts.push(`${px(xs[idx]).toFixed(1)},${py(v).toFixed(1)}`); });
      flush();
    }
  });
  svg.innerHTML = out;
}

function drawDualChart(svgId, xs, y1, c1, y2, c2, refLine) {
  const svg = $(svgId);
  const W = 420, H = 155, padL = 42, padR = 36, padT = 10, padB = 22;
  const xMin = xs[0], xMax = xs[xs.length - 1] || 1;
  const y1Max = Math.max(100, ...y1);
  const y2Vals = y2.filter(v => v !== null);
  const y2Min = y2Vals.length ? Math.min(20, ...y2Vals) : 20;
  const y2Max = y2Vals.length ? Math.max(refLine + 20, ...y2Vals) : 200;
  const px = x => padL + (x - xMin) / (xMax - xMin || 1) * (W - padL - padR);
  const py1 = y => H - padB - (y / y1Max) * (H - padT - padB);
  const py2 = y => H - padB - ((y - y2Min) / (y2Max - y2Min || 1)) * (H - padT - padB);

  let out = `<line x1="${padL}" y1="${padT}" x2="${padL}" y2="${H-padB}" stroke="#334155"/>`;
  out += `<line x1="${padL}" y1="${H-padB}" x2="${W-padR}" y2="${H-padB}" stroke="#334155"/>`;
  out += `<text x="${padL-4}" y="${padT+6}" text-anchor="end" fill="${c1}" font-size="9">${y1Max.toFixed(0)}</text>`;
  out += `<text x="${padL-4}" y="${H-padB}" text-anchor="end" fill="${c1}" font-size="9">0</text>`;
  out += `<text x="${W-padR+4}" y="${padT+6}" fill="${c2}" font-size="9">${y2Max.toFixed(0)}C</text>`;
  out += `<text x="${W-padR+4}" y="${H-padB}" fill="${c2}" font-size="9">${y2Min.toFixed(0)}C</text>`;

  const rfY = py2(refLine);
  out += `<line x1="${padL}" y1="${rfY}" x2="${W-padR}" y2="${rfY}" stroke="#a855f7" stroke-dasharray="3,3" opacity="0.55"/>`;
  const p1 = y1.map((v,i) => `${px(xs[i]).toFixed(1)},${py1(v).toFixed(1)}`).join(" ");
  out += `<polyline fill="none" stroke="${c1}" stroke-width="1.6" points="${p1}"/>`;
  const p2 = [];
  y2.forEach((v,i) => { if (v !== null) p2.push(`${px(xs[i]).toFixed(1)},${py2(v).toFixed(1)}`); });
  if (p2.length > 1) out += `<polyline fill="none" stroke="${c2}" stroke-width="1.6" stroke-dasharray="4,2" points="${p2.join(" ")}"/>`;
  out += `<text x="${padL}" y="${H-6}" fill="#64748b" font-size="9">${xMin.toFixed(1)}s</text>`;
  out += `<text x="${W-padR}" y="${H-6}" text-anchor="end" fill="#64748b" font-size="9">${xMax.toFixed(1)}s</text>`;
  svg.innerHTML = out;
}

function renderFrame(idx) {
  if (!LAST_DATA) return;
  const s = LAST_DATA.series;
  const surf = LAST_DATA.scenario_meta.surface;
  idx = Math.max(0, Math.min(idx, s.t.length - 1));
  frameIdx = idx;
  $("scrub").value = idx;
  $("timeReadout").textContent = `t = ${s.t[idx].toFixed(2)} s`;

  const svg = $("trackSvg");
  const W = 900, H = 128;
  const allPos = [...s.ego_pos, ...s.lead_pos.filter(x => x !== null)];
  const maxPos = Math.max(60, ...allPos) + 12;
  const mapX = x => 50 + (x / maxPos) * (W - 100);

  let roadBg = "#1f2937", roadLabel = "DRY ASPHALT";
  if (surf === "wet") { roadBg = "#172554"; roadLabel = "WET ASPHALT"; }
  if (surf === "icy") { roadBg = "#164e63"; roadLabel = "ICY ROAD"; }
  if (surf === "split_mu") { roadBg = "#1f2937"; roadLabel = "SPLIT-\u03bc (DRY L / ICY R)"; }

  let body = `<rect x="0" y="34" width="${W}" height="64" fill="${roadBg}"/>`;
  if (surf === "split_mu") body += `<rect x="0" y="66" width="${W}" height="32" fill="#164e63"/>`;
  body += `<line x1="0" y1="66" x2="${W}" y2="66" stroke="#475569" stroke-dasharray="12,10" stroke-width="2"/>`;
  body += `<text x="14" y="22" fill="#94a3b8" font-size="11" font-weight="700">${roadLabel} &middot; GRADE ${LAST_DATA.scenario_meta.grade_deg.toFixed(1)}&deg;</text>`;
  body += `<text x="${W-14}" y="22" text-anchor="end" fill="#e2e8f0" font-size="11" font-weight="700">${s.ego_v_kmh[idx].toFixed(1)} km/h</text>`;

  const ex = mapX(s.ego_pos[idx]);
  const lp = s.lead_pos[idx];
  const vk = $("vehPreset").value;
  const egoLen = vk === "van" ? 42 : vk === "ev_suv" ? 38 : 34;
  const egoH = vk === "van" ? 26 : vk === "ev_suv" ? 23 : 19;

  // Radar beam cone
  const coneColor = s.dropout[idx] ? "#ef4444" : "#38bdf8";
  body += `<polygon points="${ex+egoLen},${66} ${ex+egoLen+95},${44} ${ex+egoLen+95},${88}" fill="${coneColor}" opacity="${s.dropout[idx] ? 0.14 : 0.18}"/>`;

  // Ego vehicle
  const egoColor = s.aeb[idx] ? "#ef4444" : s.warn[idx] ? "#f59e0b" : "#3b82f6";
  body += `<rect x="${ex}" y="${66 - egoH/2}" width="${egoLen}" height="${egoH}" rx="4" fill="${egoColor}" stroke="#f8fafc" stroke-width="1"/>`;
  body += `<text x="${ex + egoLen/2}" y="${66 + 4}" text-anchor="middle" fill="#fff" font-size="8" font-weight="700">EGO</text>`;

  // Lead vehicle + gap tape
  if (lp !== null) {
    const lx = mapX(lp);
    body += `<rect x="${lx}" y="56" width="32" height="20" rx="4" fill="#64748b" stroke="#e2e8f0" stroke-width="1"/>`;
    body += `<text x="${lx+16}" y="69" text-anchor="middle" fill="#fff" font-size="8" font-weight="700">TGT</text>`;
    const gap = s.true_range[idx];
    if (gap !== null && gap > 0) {
      body += `<line x1="${ex+egoLen}" y1="112" x2="${lx}" y2="112" stroke="#10b981" stroke-width="1.5"/>`;
      body += `<text x="${(ex+egoLen+lx)/2}" y="124" text-anchor="middle" fill="#6ee7b7" font-size="10">${gap.toFixed(1)} m gap</text>`;
    }
  }
  svg.innerHTML = body;

  const mode = s.mode[idx];
  const mCls = mode.includes("FULL") ? "on-red" : mode.includes("PARTIAL") || mode.includes("WARN") ? "on-amber" : mode.startsWith("ACC") ? "on-blue" : "";
  const pills = [
    `<span class="pill ${mCls}">${mode}</span>`,
    `<span class="pill ${s.abs[idx] ? "on-amber" : ""}">ABS</span>`,
    `<span class="pill ${s.locked[idx] ? "on-red" : ""}">LOCK</span>`,
    `<span class="pill ${s.dropout[idx] ? "on-red" : ""}">RADAR DROP</span>`,
    `<span class="pill ${s.degraded[idx] ? "on-amber" : ""}">DEGRADED</span>`,
  ];
  $("statusPills").innerHTML = pills.join("");
}

function stopPlay() {
  if (playTimer) { clearInterval(playTimer); playTimer = null; }
  $("playBtn").innerHTML = "&#9654; Play";
}

$("playBtn").addEventListener("click", () => {
  if (!LAST_DATA) return;
  if (playTimer) { stopPlay(); return; }
  if (frameIdx >= LAST_DATA.series.t.length - 1) frameIdx = 0;
  $("playBtn").innerHTML = "&#10074;&#10074; Pause";
  playTimer = setInterval(() => {
    if (frameIdx >= LAST_DATA.series.t.length - 1) { stopPlay(); return; }
    renderFrame(frameIdx + 2);
  }, 40);
});

$("scrub").addEventListener("input", e => { stopPlay(); renderFrame(parseInt(e.target.value, 10)); });
$("runBtn").addEventListener("click", runSim);
$("vehPreset").addEventListener("change", e => applyVehiclePreset(e.target.value));

$("saveBaseBtn").addEventListener("click", () => {
  if (!LAST_DATA) return;
  BASELINE = { label: VEHICLES[$("vehPreset").value]?.label || "Custom", data: LAST_DATA };
  renderCompare();
});

function renderCompare() {
  if (!BASELINE || !LAST_DATA) return;
  $("comparePanel").style.display = "block";
  const a = BASELINE.data.metrics, b = LAST_DATA.metrics;
  const rows = [
    ["Outcome", a.collision ? "IMPACT" : "SAFE", b.collision ? "IMPACT" : "SAFE"],
    ["Min Gap (m)", a.min_range_m ?? "n/a", b.min_range_m ?? "n/a"],
    ["Stopping Dist (m)", a.stopping_distance_m ?? "n/a", b.stopping_distance_m ?? "n/a"],
    ["Peak Decel (m/s\u00b2)", a.max_decel_mps2, b.max_decel_mps2],
    ["Peak Disc Temp (\u00b0C)", a.peak_disc_temp_c ?? "n/a", b.peak_disc_temp_c ?? "n/a"],
    ["Min Fade Factor", a.min_fade_factor ?? "n/a", b.min_fade_factor ?? "n/a"],
    ["ABS Active (%)", a.abs_active_pct, b.abs_active_pct],
  ];
  const curLabel = VEHICLES[$("vehPreset").value]?.label || "Custom";
  $("compareTable").innerHTML =
    `<tr><th>Metric</th><th>Baseline: ${BASELINE.label}</th><th>Current: ${curLabel}</th></tr>` +
    rows.map(([k,v1,v2]) => `<tr><td>${k}</td><td>${v1}</td><td>${v2}</td></tr>`).join("");
}

$("csvBtn").addEventListener("click", () => {
  if (!LAST_DATA) return;
  const s = LAST_DATA.series;
  const cols = Object.keys(s);
  const lines = [cols.join(",")];
  for (let i = 0; i < s.t.length; i++) lines.push(cols.map(c => s[c][i] ?? "").join(","));
  const blob = new Blob([lines.join("\n")], {type: "text/csv"});
  const url = URL.createObjectURL(blob);
  const a = document.createElement("a");
  a.href = url; a.download = "vecu_adas_run.csv"; a.click();
  URL.revokeObjectURL(url);
});

async function init() {
  const resp = await fetch("/api/presets");
  const json = await resp.json();
  VEHICLES = json.vehicles;
  SCENARIOS = json.scenarios;
  $("vehPreset").innerHTML = Object.entries(VEHICLES).map(([k,v]) => `<option value="${k}">${v.label}</option>`).join("");
  $("vehPreset").value = "sedan";
  applyVehiclePreset("sedan");
  $("scenarioPresets").innerHTML = Object.entries(SCENARIOS).map(([k,v]) => `<button class="chip" data-sc="${k}">${v.label}</button>`).join("");
  document.querySelectorAll(".chip").forEach(btn => btn.addEventListener("click", () => applyScenarioPreset(btn.dataset.sc)));
  applyScenarioPreset("aeb_dry");
}
init();
</script>
</body>
</html>
"""


class WorkbenchHandler(BaseHTTPRequestHandler):
    def log_message(self, format: str, *args: Any) -> None:
        pass  # keep terminal clean

    def _send_json(self, payload: dict[str, Any], status: int = HTTPStatus.OK) -> None:
        raw = json.dumps(payload).encode("utf-8")
        self.send_response(status)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(raw)))
        self.end_headers()
        self.wfile.write(raw)

    def do_GET(self) -> None:
        parsed = urllib.parse.urlparse(self.path)
        if parsed.path in ("/", "/index.html"):
            raw = DASHBOARD_HTML.encode("utf-8")
            self.send_response(HTTPStatus.OK)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.send_header("Content-Length", str(len(raw)))
            self.end_headers()
            self.wfile.write(raw)
        elif parsed.path == "/api/presets":
            self._send_json({"vehicles": VEHICLE_PRESETS, "scenarios": SCENARIO_PRESETS})
        else:
            self.send_error(HTTPStatus.NOT_FOUND, "Not found")

    def do_POST(self) -> None:
        if self.path != "/api/simulate":
            self.send_error(HTTPStatus.NOT_FOUND, "Not found")
            return
        try:
            length = int(self.headers.get("Content-Length", "0"))
            body = self.rfile.read(length) if length > 0 else b"{}"
            req = json.loads(body.decode("utf-8"))
            result = run_simulation_payload(req)
            self._send_json(result)
        except Exception as exc:
            self._send_json({"error": str(exc)}, status=HTTPStatus.BAD_REQUEST)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Launch the VECU-ADAS interactive web workbench.")
    parser.add_argument("--host", default="127.0.0.1", help="Bind host (default: 127.0.0.1)")
    parser.add_argument("--port", type=int, default=8000, help="Bind port (default: 8000)")
    parser.add_argument("--no-browser", action="store_true", help="Do not auto-open browser.")
    args = parser.parse_args(argv if argv is not None else sys.argv[1:])

    server = ThreadingHTTPServer((args.host, args.port), WorkbenchHandler)
    url = f"http://{args.host}:{args.port}"
    print(f"VECU-ADAS Interactive Workbench running at {url}  (Press Ctrl+C to stop)")
    if not args.no_browser:
        webbrowser.open(url)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print("\nStopping workbench.")
    finally:
        server.server_close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
