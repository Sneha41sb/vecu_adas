# VECU-ADAS: Mechanical-First Vehicle Dynamics & Virtual ECU Platform (ACC + AEB)

An educational, pure-Python (standard library only, zero required dependencies) Software-in-the-Loop (SIL) simulation of longitudinal vehicle dynamics, virtual ECUs, and a Virtual CAN bus.

> **Scope Disclaimer:** This project is an academic and engineering learning simulation. It does **not** claim production readiness, ISO 26262 compliance, Euro NCAP certification, or real-road safety applicability.

## Architecture

```text
Physical World (FourWheelVehiclePlant + LeadVehicleProfile)
   │  chassis wheel speeds / thermal warnings / ABS state (NO hidden ground truth)
   ▼
Virtual CAN Bus (0x100..0x210, priority arbitration, latency, drop fault injection)
   ├──► Sensor ECU  (radar noise/latency/dropout + ego speed + 2-state Kalman filter)
   ├──► ADAS ECU    (PID + collision risk + ACC + AEB + supervisory FSM; isolated from plant)
   └──► Actuation ECU (powertrain first-order lag, saturation, rate limit, watchdog, diagnostics)
```

| Package | Lessons | Purpose |
| :--- | :---: | :--- |
| `src/vecu_adas/plant/` | 1–7 | Longitudinal FBD, drag/rolling/grade, axle load transfer, piecewise & Pacejka tyre models, 4-wheel dynamics, ABS, hydraulic lag & thermal brake fade. |
| `src/vecu_adas/actuation/` | 8 | First-order powertrain lag, brake-over-drive override, torque/rate limits, distribution, watchdog timeout, diagnostics. |
| `src/vecu_adas/adas/` | 9–10 | Anti-windup PID, TTC/required-decel risk estimator, ACC speed + headway following, AEB, supervisory FSM. |
| `src/vecu_adas/sensors/` | 11 | Noisy/delayed radar with dropout & bias faults, ego wheel-speed sensor, 2-state linear Kalman filter. |
| `src/vecu_adas/can/` | 12 | Priority-arbitrated Virtual CAN bus, message IDs, latency, dropouts, trace logging, utilization stats. |
| `src/vecu_adas/sim/` | 13 | Multi-rate closed-loop SIL runner and fault-injection scenario suite. |
| `src/vecu_adas/analysis/` | 14 | Validation KPIs, ECU execution timing (mean/p95/max), and CLI benchmark runner with CSV export. |

## Running Tests & Benchmarks

Run all unit and integration tests:

```bash
python3 -m unittest discover -s tests -v
```

Run the closed-loop validation benchmark suite (12 scenarios, timing report, and optional CSV / time-series export):

```bash
PYTHONPATH=src python3 -m vecu_adas.analysis.runner --timing-report
PYTHONPATH=src python3 -m vecu_adas.analysis.runner --csv results.csv --scenario downhill_brake_fade --timeseries fade.csv
```

Optional visualization (requires `pip install matplotlib`):

```bash
python3 scripts/plot_results.py fade.csv --out fade.png
```

See [docs/assumptions.md](docs/assumptions.md) for governing equations, default SI parameters, and documented model limitations.
