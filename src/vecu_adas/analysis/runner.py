"""CLI benchmark runner: ``python3 -m vecu_adas.analysis.runner``."""

from __future__ import annotations

import argparse
import csv
import pathlib
import sys

from vecu_adas.sim import ClosedLoopSimulation, SimulationResult, builtin_scenarios

from .metrics import ValidationMetrics, compute_validation_metrics


def run_all_benchmarks() -> list[ValidationMetrics]:
    results: list[ValidationMetrics] = []
    for name, scenario in builtin_scenarios().items():
        sim = ClosedLoopSimulation(scenario)
        res = sim.run()
        set_v = (
            scenario.acc_set_speed_mps
            if name in ("acc_cruise", "acc_uphill_grade", "downhill_brake_fade")
            else None
        )
        results.append(compute_validation_metrics(res, acc_set_speed_mps=set_v))
    return results


def print_summary(metrics_list: list[ValidationMetrics]) -> None:
    header = (
        f"{'Scenario':<25} {'Coll':<5} {'MinGap':>7} {'V_end':>6} "
        f"{'MaxDec':>7} {'PeakT':>6} {'MinFd':>6} {'ABS%':>5} {'AEB':<4} {'CAN%':>5} {'ADAS_p95':>9}"
    )
    print(header)
    print("-" * len(header))
    for m in metrics_list:
        gap = f"{m.min_range_m:6.2f}m" if m.min_range_m is not None else "    n/a"
        temp = f"{m.peak_disc_temp_c:5.1f}C" if m.peak_disc_temp_c is not None else "   n/a"
        fade = f"{m.min_fade_factor:6.2f}" if m.min_fade_factor is not None else "   n/a"
        print(
            f"{m.scenario_name:<25} "
            f"{'YES' if m.collision else 'NO':<5} "
            f"{gap:>7} "
            f"{m.final_ego_speed_mps:5.2f} "
            f"{m.max_decel_mps2:6.2f} "
            f"{temp:>6} "
            f"{fade:>6} "
            f"{100.0 * m.abs_active_fraction:4.1f}% "
            f"{'YES' if m.aeb_triggered else 'NO':<4} "
            f"{100.0 * m.can_utilization:4.1f}% "
            f"{m.adas_timing.p95_us:7.1f}us"
        )


def print_timing_report(metrics_list: list[ValidationMetrics]) -> None:
    print("\nECU Execution Timing Summary (host wall-clock, indicative only):")
    header = f"{'Scenario':<25} {'Sensor p95/max':>17} {'ADAS p95/max':>17} {'Actuat p95/max':>17} {'CAN lat':>9}"
    print(header)
    print("-" * len(header))
    for m in metrics_list:
        s_str = f"{m.sensor_timing.p95_us:6.1f}/{m.sensor_timing.max_us:6.1f}us"
        a_str = f"{m.adas_timing.p95_us:6.1f}/{m.adas_timing.max_us:6.1f}us"
        u_str = f"{m.actuation_timing.p95_us:6.1f}/{m.actuation_timing.max_us:6.1f}us"
        print(f"{m.scenario_name:<25} {s_str:>17} {a_str:>17} {u_str:>17} {m.can_avg_latency_ms:7.3f}ms")


def export_csv(metrics_list: list[ValidationMetrics], path: pathlib.Path) -> None:
    with path.open("w", newline="", encoding="utf-8") as f:
        writer = csv.writer(f)
        writer.writerow(
            [
                "scenario_name",
                "collision",
                "min_range_m",
                "final_ego_speed_mps",
                "stopping_distance_m",
                "max_decel_mps2",
                "rms_speed_error_mps",
                "peak_disc_temp_c",
                "min_fade_factor",
                "abs_active_fraction",
                "locked_wheel_fraction",
                "aeb_triggered",
                "degraded_triggered",
                "radar_dropout_steps",
                "can_drop_rate",
                "can_avg_latency_ms",
                "can_utilization",
                "sensor_p95_us",
                "adas_p95_us",
                "actuation_p95_us",
            ]
        )
        for m in metrics_list:
            writer.writerow(
                [
                    m.scenario_name,
                    m.collision,
                    m.min_range_m,
                    m.final_ego_speed_mps,
                    m.stopping_distance_m,
                    m.max_decel_mps2,
                    m.rms_speed_error_mps,
                    m.peak_disc_temp_c,
                    m.min_fade_factor,
                    m.abs_active_fraction,
                    m.locked_wheel_fraction,
                    m.aeb_triggered,
                    m.degraded_triggered,
                    m.radar_dropout_steps,
                    m.can_drop_rate,
                    m.can_avg_latency_ms,
                    m.can_utilization,
                    m.sensor_timing.p95_us,
                    m.adas_timing.p95_us,
                    m.actuation_timing.p95_us,
                ]
            )


def export_timeseries_csv(result: SimulationResult, path: pathlib.Path, *, stride: int = 1) -> None:
    """Export per-step simulation telemetry for plotting in Matplotlib/Excel."""
    step = max(1, int(stride))
    with path.open("w", newline="", encoding="utf-8") as f:
        writer = csv.writer(f)
        writer.writerow(
            [
                "time_s",
                "ego_pos_m",
                "ego_speed_mps",
                "ego_accel_mps2",
                "lead_pos_m",
                "lead_speed_mps",
                "true_range_m",
                "raw_range_m",
                "filtered_range_m",
                "adas_mode",
                "target_accel_mps2",
                "drive_torque_nm",
                "brake_torque_nm",
                "max_disc_temp_c",
                "min_fade_factor",
                "abs_active",
                "wheel_locked",
                "collision_warning",
                "aeb_active",
                "degraded_mode",
                "radar_dropout_active",
                "fault_codes",
            ]
        )
        for row in result.logs[::step]:
            writer.writerow(
                [
                    f"{row.time_s:.4f}",
                    f"{row.ego_pos_m:.4f}",
                    f"{row.ego_speed_mps:.4f}",
                    f"{row.ego_accel_mps2:.4f}",
                    "" if row.lead_pos_m is None else f"{row.lead_pos_m:.4f}",
                    "" if row.lead_speed_mps is None else f"{row.lead_speed_mps:.4f}",
                    "" if row.true_range_m is None else f"{row.true_range_m:.4f}",
                    "" if row.raw_range_m is None else f"{row.raw_range_m:.4f}",
                    "" if row.filtered_range_m is None else f"{row.filtered_range_m:.4f}",
                    row.adas_mode,
                    f"{row.target_accel_mps2:.4f}",
                    f"{row.drive_torque_nm:.2f}",
                    f"{row.brake_torque_nm:.2f}",
                    "" if row.max_disc_temp_c is None else f"{row.max_disc_temp_c:.2f}",
                    "" if row.min_fade_factor is None else f"{row.min_fade_factor:.4f}",
                    int(row.abs_active),
                    int(row.wheel_locked),
                    int(row.collision_warning),
                    int(row.aeb_active),
                    int(row.degraded_mode),
                    int(row.radar_dropout_active),
                    "|".join(row.fault_codes),
                ]
            )


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Run VECU-ADAS SIL validation scenarios.")
    parser.add_argument("--csv", type=pathlib.Path, help="Export summary KPIs to CSV.")
    parser.add_argument(
        "--scenario",
        type=str,
        help="Single scenario name to export time-series telemetry for.",
    )
    parser.add_argument(
        "--timeseries",
        type=pathlib.Path,
        help="Output CSV path for --scenario time-series export.",
    )
    parser.add_argument(
        "--stride",
        type=int,
        default=5,
        help="Row subsampling stride for --timeseries CSV (default: 5 = 100 Hz).",
    )
    parser.add_argument(
        "--timing-report",
        action="store_true",
        help="Print detailed ECU execution timing (p95/max us) and CAN latency.",
    )
    args = parser.parse_args(argv if argv is not None else sys.argv[1:])

    metrics_list = run_all_benchmarks()
    print_summary(metrics_list)
    if args.timing_report:
        print_timing_report(metrics_list)

    if args.csv is not None:
        export_csv(metrics_list, args.csv)
        print(f"\nExported validation metrics CSV to {args.csv}")

    if args.scenario is not None:
        scenarios = builtin_scenarios()
        if args.scenario not in scenarios:
            parser.error(f"Unknown scenario '{args.scenario}'. Available: {sorted(scenarios)}")
        if args.timeseries is None:
            parser.error("--timeseries PATH is required when using --scenario")
        res = ClosedLoopSimulation(scenarios[args.scenario]).run()
        export_timeseries_csv(res, args.timeseries, stride=args.stride)
        print(f"Exported time-series CSV for '{args.scenario}' to {args.timeseries}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
