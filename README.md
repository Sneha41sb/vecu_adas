# VECU-ADAS: Mechanical-First Vehicle Dynamics & Virtual ECU Platform (ACC + AEB)

An interactive, pure-Python **Software-in-the-Loop (SIL)** simulation platform for testing **Adaptive Cruise Control (ACC)**, **Autonomous Emergency Braking (AEB)**, **ABS**, **brake hydraulics & thermal fade**, **radar/Kalman perception**, and **Virtual CAN** communication — with **zero external dependencies required**.

Built for **students, mechanical/chassis engineers, ADAS engineers, and industry stakeholders** who want to configure a vehicle, inject real-world faults, inspect telemetry, and compare stopping performance side by side.

> **Scope Disclaimer:** This project is an academic and engineering simulation study for learning and early concept exploration. It does **not** claim production readiness, ISO 26262 compliance, Euro NCAP certification, or real-road safety applicability.

---

## Quick Start (For Users — No Coding Needed)

1. **Make sure Python 3.10+ is installed** (no `pip install` needed!).
2. **Clone or open this folder** in a terminal:
   ```bash
   cd vecu_adas
   ```
3. **Launch the Interactive Web Workbench:**
   ```bash
   PYTHONPATH=src python3 scripts/web_app.py
   ```
4. **Open [http://127.0.0.1:8000](http://127.0.0.1:8000)** in your browser (it opens automatically unless you add `--no-browser`).

---

## Step-by-Step User Guide (Start to End)

### Step 1 — Pick a Test Scenario
Click any one-click preset at the top left:
- **AEB Stop — Dry / Wet / Icy** — emergency stop against a stationary car on different road grip levels.
- **Split-μ Stop** — dry asphalt on the left wheels, ice on the right wheels.
- **ACC Lead Braking** — highway cruising behind a lead vehicle that brakes suddenly.
- **Mountain Brake Fade** — sustained `-7°` downhill descent heating brake discs past `150 °C` until fade engages.
- **Fault: Radar Blackout** — simulates a temporary `0.35 s` radar loss while the Kalman filter coasts the track.
- **Fault: 65% Brakes** — simulates worn/degraded brake actuation (`degraded_mode` active).

### Step 2 — Choose or Build Your Vehicle
Select a ready-made industry archetype from **Vehicle Archetype**:
- **Mid-Size Sedan (Baseline)** — `1500 kg`, `L=2.70 m`, `h_cg=0.55 m`
- **Compact Hatchback** — `1250 kg`, `L=2.55 m`, `h_cg=0.52 m`
- **Electric SUV** — `2250 kg`, `L=2.90 m`, `h_cg=0.66 m`
- **Light Commercial Van** — `2800 kg`, `L=3.20 m`, `h_cg=0.88 m`
- **Performance Coupe** — `1420 kg`, `L=2.65 m`, `h_cg=0.45 m`

Or edit any parameter directly: **mass (`kg`)**, **wheelbase (`m`)**, **CG height (`m`)**, **front weight bias (`%`)**, **drag coefficient ($C_d$)**, **frontal area ($\text{m}^2$)**, **rolling resistance ($C_{rr}$)**, and **wheel radius (`m`)**.

### Step 3 — Customize Road & Faults (Optional)
- Choose **Test Type** (`AEB Stationary`, `ACC Braking Lead`, `ACC Open Road`) and **Road Surface** (`dry`, `wet`, `icy`, `split_mu`).
- Drag sliders for **Initial Speed**, **Target Gap**, **Road Grade (`-10°` to `+10°`)**, and **Radar Latency (`0–160 ms`)**.
- Toggle **ABS**, **Hydraulics/Thermal Fade**, **Radar Blackout**, **CAN Frame Drop**, or inject **Radar Range Bias (`m`)** and **Brake Health (`%`)**.

### Step 4 — Click `▶ Run Simulation` & Read the Results
- **Verdict Banner:** Shows **`PASS`** (safe stop) or **`COLLISION`** (with impact speed & % speed reduction), plus automated engineering insights (theoretical friction stopping floor $v_0^2/(2\mu g)$, rear-axle load transfer, ABS %, disc fade loss %, and fault impact).
- **KPI Cards:** Outcome, Min Gap / Stopping Distance, Peak Decel ($\text{m/s}^2$ & $g$), Peak Disc Temp & Fade %, ABS/Lock %, and CAN Bus / ADAS p95 timing.
- **Animated Track Replay:** Use **Play / Pause** or the **scrub slider** to watch ego vs. target position, radar beam cone, live gap tape, and status pills (`ACC`, `AEB`, `ABS`, `LOCK`, `RADAR DROP`, `DEGRADED`).
- **4 Live Charts:** Ego Speed (`km/h`), Range (True vs. Raw Radar vs. Kalman Filtered), Brake Torque + Disc Temperature (with `150 °C` fade onset line), and Longitudinal Acceleration.

### Step 5 — Compare Vehicles & Export Data
- Click **`Save as Baseline`**, switch to a different vehicle (e.g., Sedan → Electric SUV or Commercial Van), and click **`Run Simulation`** to get a **side-by-side comparison table**.
- Click **`Export CSV`** to download the time-series telemetry for Excel, Google Sheets, Python, or MATLAB.

### Step 6 — Stop the Server
Press **`Ctrl + C`** in the terminal when finished.

---

## System Architecture

```text
Physical World (FourWheelVehiclePlant [500 Hz] + LeadVehicleProfile)
   │  wheel speeds, thermal warning, ABS state  (NO hidden ground truth)
   ▼
Virtual CAN Bus (11-bit priority IDs 0x100..0x210, latency, drop faults)
   ├──► Sensor ECU    [50 Hz]  — radar noise/latency/dropout + 2-state Kalman filter
   ├──► ADAS ECU      [50 Hz]  — PID + collision risk + ACC + AEB + FSM (isolated from plant)
   └──► Actuation ECU [100 Hz] — powertrain lag, limits, brake priority, watchdog, diagnostics
```

| Package | Lessons | Description |
| :--- | :---: | :--- |
| `src/vecu_adas/plant/` | 1–7 | Longitudinal FBD, drag/rolling/grade, axle load transfer, piecewise & Pacejka tyres (`dry`/`wet`/`icy`/`split_mu`), 4-wheel rotational dynamics, ABS hysteresis, hydraulic lag & lumped disc thermal fade. |
| `src/vecu_adas/actuation/` | 8 | Exact ZOH first-order powertrain lag, saturation, slew-rate limits, brake-over-drive override, torque split, watchdog timeout, efficiency fault injection, and diagnostics. |
| `src/vecu_adas/adas/` | 9–10 | Anti-windup PID, TTC & required-decel risk estimator, ACC speed + time-gap headway, AEB with standstill latch, supervisory FSM. **AST-verified to never import `plant/`.** |
| `src/vecu_adas/sensors/` | 11 | Forward radar (noise, FIFO latency, dropouts, bias faults), ego wheel-speed sensor, pure-Python 2-state `[range, range_rate]` linear Kalman filter. |
| `src/vecu_adas/can/` | 12 | Priority-arbitrated Virtual CAN bus (`0x100`–`0x210`), latency, selective/random drops, trace logging, utilization stats. |
| `src/vecu_adas/sim/` | 13 | Multi-rate SIL runner with 12 built-in validation & fault-injection scenarios. |
| `src/vecu_adas/analysis/` | 14 | KPI calculator, host wall-clock timing stats (mean/p95/max µs), CLI runner, CSV exports. |
| `scripts/` | — | `web_app.py` (zero-install browser workbench) and `plot_results.py` (optional Matplotlib dashboard). |

---

## Developer / CLI Usage

### Run All 74 Automated Tests
```bash
python3 -m unittest discover -s tests -v
```

### Run the 12-Scenario Validation Benchmark & Timing Report
```bash
PYTHONPATH=src python3 -m vecu_adas.analysis.runner --timing-report
```

### Export Summary & Time-Series CSVs
```bash
PYTHONPATH=src python3 -m vecu_adas.analysis.runner \
  --csv results.csv \
  --scenario downhill_brake_fade \
  --timeseries fade.csv
```

### Optional Matplotlib Plotting
```bash
pip install matplotlib
python3 scripts/plot_results.py fade.csv --out fade.png
```

---

## Sample Validation Results (Baseline Mid-Size Sedan)

```text
Scenario                  Coll   MinGap  V_end  MaxDec  PeakT  MinFd  ABS% AEB   CAN%  ADAS_p95
-----------------------------------------------------------------------------------------------
acc_cruise                NO        n/a 25.09   0.15  25.0C   1.00  0.1% NO    8.9%     6.7us
acc_uphill_grade          NO        n/a 24.62   1.01  25.0C   1.00  0.0% NO    8.9%     8.1us
downhill_brake_fade       NO        n/a 20.36   0.36 160.3C   0.98 99.9% NO    8.9%     6.8us
acc_follow_lead_braking   NO     20.36m 10.09   2.92  67.1C   1.00 57.0% NO    8.9%     8.3us
aeb_stationary_dry        NO      5.14m  0.00   7.92  61.9C   1.00 90.3% YES   8.9%     6.2us
aeb_stationary_wet        YES    -0.17m  0.00   5.93  60.1C   1.00 37.0% YES   8.9%     5.9us
aeb_stationary_icy        YES   -38.61m  5.53   1.98  32.9C   1.00 23.1% YES   8.9%     5.6us
aeb_radar_dropout         NO      5.43m  0.00   7.91  53.9C   1.00 85.5% YES   8.9%     6.1us
aeb_can_drop              NO      4.46m  0.00   7.92  53.9C   1.00 83.0% YES   8.9%    10.9us
aeb_split_mu              YES    -5.81m  0.83   5.13  66.3C   1.00 35.3% YES   8.9%     6.1us
aeb_radar_bias            NO      0.80m  0.00   7.91  53.7C   1.00 82.2% YES   8.9%     6.4us
aeb_brake_degraded        YES    -4.54m  0.54   5.34  53.0C   1.00 35.3% YES   8.9%     5.9us
```

*(Why do wet/icy/split-μ/degraded cases collide? A realistic TTC-only AEB that does **not** peek at hidden road friction $\mu$ cannot beat Newton's stopping-distance limit $v_0^2/(2\mu g)$ — instead it faithfully mitigates impact speed.)*

---

## Documentation & Study Guide

- **Equations, Parameters & Limitations:** [docs/assumptions.md](docs/assumptions.md)
- **Full 14-Lesson Study Guide & Interview Prep (PDF):** [docs/VECU_ADAS_Complete_Study_Guide.pdf](docs/VECU_ADAS_Complete_Study_Guide.pdf)
- **Editable Study Guide Source (Markdown):** [docs/VECU_ADAS_Complete_Study_Guide.md](docs/VECU_ADAS_Complete_Study_Guide.md)

## Known Limitations

- **1-DOF longitudinal motion only** — no lateral/yaw dynamics (split-μ creates unequal forces without yaw pull).
- **Quasi-static axle load transfer** — suspension spring/damper pitch transients are omitted.
- **Lumped single-mass disc thermal model** — constant cooling coefficient $UA$, no fluid boiling/vapour lock or pad wear.
- **Host-OS timing benchmarks** — µs timings are indicative Python profiling metrics, not hard real-time embedded ECU WCET guarantees.
