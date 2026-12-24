"""Optional Matplotlib dashboard for VECU-ADAS time-series CSV exports.

Usage:
    PYTHONPATH=src python3 -m vecu_adas.analysis.runner --scenario aeb_stationary_dry --timeseries aeb.csv
    python3 scripts/plot_results.py aeb.csv --out aeb.png
"""

from __future__ import annotations

import argparse
import csv
import pathlib
import sys


def _float_col(rows: list[dict[str, str]], key: str) -> list[float]:
    return [float(r[key]) if r[key] != "" else float("nan") for r in rows]


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Plot a VECU-ADAS time-series CSV.")
    parser.add_argument("csv_path", type=pathlib.Path, help="Input time-series CSV path.")
    parser.add_argument("--out", type=pathlib.Path, help="Optional PNG output path.")
    args = parser.parse_args(argv if argv is not None else sys.argv[1:])

    try:
        import matplotlib.pyplot as plt  # type: ignore[import-not-found]
    except ImportError:
        print(
            "matplotlib is not installed. Install it with `pip install matplotlib` "
            "or open the exported CSV directly in Excel/Sheets.",
            file=sys.stderr,
        )
        return 1

    with args.csv_path.open("r", encoding="utf-8") as f:
        rows = list(csv.DictReader(f))
    if not rows:
        print(f"No rows found in {args.csv_path}", file=sys.stderr)
        return 1

    t = _float_col(rows, "time_s")
    v_ego = _float_col(rows, "ego_speed_mps")
    a_ego = _float_col(rows, "ego_accel_mps2")
    r_true = _float_col(rows, "true_range_m")
    r_raw = _float_col(rows, "raw_range_m")
    r_filt = _float_col(rows, "filtered_range_m")
    brake_nm = _float_col(rows, "brake_torque_nm")
    disc_temp = _float_col(rows, "max_disc_temp_c")

    fig, axes = plt.subplots(4, 1, figsize=(10, 10), sharex=True)
    fig.suptitle(f"VECU-ADAS Telemetry: {args.csv_path.name}")

    axes[0].plot(t, v_ego, label="Ego speed [m/s]")
    axes[0].set_ylabel("Speed [m/s]")
    axes[0].grid(True)
    axes[0].legend(loc="best")

    axes[1].plot(t, a_ego, color="tab:orange", label="Ego accel [m/s^2]")
    axes[1].set_ylabel("Accel [m/s^2]")
    axes[1].grid(True)
    axes[1].legend(loc="best")

    axes[2].plot(t, r_true, label="True range [m]")
    axes[2].plot(t, r_raw, ".", alpha=0.35, label="Raw radar [m]")
    axes[2].plot(t, r_filt, "--", label="Kalman range [m]")
    axes[2].set_ylabel("Range [m]")
    axes[2].grid(True)
    axes[2].legend(loc="best")

    axes[3].plot(t, brake_nm, color="tab:red", label="Brake torque [N*m]")
    axes[3].set_ylabel("Brake [N*m]")
    axes[3].set_xlabel("Time [s]")
    axes[3].grid(True)
    ax3b = axes[3].twinx()
    ax3b.plot(t, disc_temp, color="tab:purple", linestyle="--", label="Max disc temp [C]")
    ax3b.set_ylabel("Temp [C]")
    axes[3].legend(loc="upper left")
    ax3b.legend(loc="upper right")

    plt.tight_layout()
    if args.out is not None:
        plt.savefig(args.out, dpi=150)
        print(f"Saved plot to {args.out}")
    else:
        plt.show()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
