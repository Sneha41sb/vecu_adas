# VECU-ADAS Vehicle Plant — Parameters, Units, and Modeling Assumptions

> **Scope Disclaimer:** This project is an academic and engineering simulation study for learning mechanical vehicle dynamics, control systems, and virtual ECU integration. It does **not** claim ISO 26262 compliance, production safety, Euro NCAP certification, or real-road applicability.

## 1. Phase 1 Longitudinal Plant Governing Equations

In the road-aligned coordinate frame ($+s$ forward along the road surface, $+n$ upward normal to the road, uphill road grade $\theta > 0$):

$$m \frac{dv}{dt} = F_{\text{tractive}} - F_{\text{brake}} - F_{\text{drag}} - F_{\text{rolling}} - m g \sin\theta$$

$$\frac{ds}{dt} = v$$

where:
- $F_{\text{drag}} = \frac{1}{2} \rho C_d A v^2$ (for $v \ge 0$, zero ambient wind assumed)
- $F_{\text{rolling}} = C_{rr} m g \cos\theta$ (when moving; acts as a static breakaway threshold at $v = 0$)

## 2. Documented Baseline Parameters (Configurable Simulation Assumptions)

| Symbol | Code Field | Default Value | SI Unit | Source / Engineering Basis |
| :--- | :--- | :--- | :--- | :--- |
| $m$ | `mass_kg` | `1500.0` | $\text{kg}$ | Configurable baseline assumption representing a mid-size passenger sedan curb mass plus one occupant and test instrumentation. |
| $\rho$ | `air_density_kg_m3` | `1.225` | $\text{kg/m}^3$ | International Standard Atmosphere (ISA) dry air density at sea level ($15\,^\circ\text{C}$, $101.325\,\text{kPa}$). |
| $C_d$ | `drag_coefficient` | `0.29` | $-$ | Configurable baseline assumption typical of a modern mid-size passenger sedan. |
| $A$ | `frontal_area_m2` | `2.20` | $\text{m}^2$ | Configurable baseline assumption typical of a mid-size passenger sedan projected frontal area. |
| $C_{rr}$ | `rolling_resistance_coeff` | `0.011` | $-$ | Configurable baseline assumption for a passenger radial tyre on dry, smooth asphalt at highway inflation pressure. |
| $g$ | `gravity_mps2` | `9.81` | $\text{m/s}^2$ | Standard Earth gravitational acceleration. |
| $L$ | `wheelbase_m` | `2.70` | $\text{m}$ | Configurable baseline assumption for a mid-size passenger sedan wheelbase ($L = l_f + l_r$). |
| $h_{cg}$ | `cg_height_m` | `0.55` | $\text{m}$ | Configurable baseline assumption for CG height perpendicular to the road surface. |
| $l_f$ | `cg_to_front_axle_m` | `1.18` | $\text{m}$ | Configurable baseline assumption giving ~56.3% static front weight distribution on level ground. |
| $l_r$ | `cg_to_rear_axle_m` | `1.52` | $\text{m}$ | Configurable baseline assumption giving ~43.7% static rear weight distribution on level ground. |

## 3. Stage 2A Axle Load Transfer Equations & Assumptions

With uphill grade $\theta > 0$ and longitudinal acceleration $a_x = dv/dt$ ($a_x < 0$ during braking):

$$N_f = m g \left(\frac{l_r}{L}\cos\theta - \frac{h_{cg}}{L}\sin\theta\right) - \frac{m h_{cg}}{L} a_x$$

$$N_r = m g \left(\frac{l_f}{L}\cos\theta + \frac{h_{cg}}{L}\sin\theta\right) + \frac{m h_{cg}}{L} a_x$$

- **Quasi-static pitch assumption:** Suspension spring/damper pitch transients are omitted; pitch moment equilibrium is evaluated instantaneously at each step.
- **Lateral symmetry:** Left and right wheel loads split evenly ($N_{fl}=N_{fr}=N_f/2$, $N_{rl}=N_{rr}=N_r/2$).
- **Wheel-lift guard:** Normal forces are physically non-negative ($N_f, N_r \ge 0$); if extreme deceleration/acceleration lifts an axle, that axle clamps to $0\,\text{N}$ and the opposite axle carries $m g \cos\theta$.

## 4. Stage 2B (Part 1) Slip-Based Tyre Model & Surface Presets

Unified longitudinal slip ratio $\lambda \in [-1.0, 1.0]$ with low-speed regularization $v_{\text{eps}} = 0.5\,\text{m/s}$:

$$\lambda = \frac{\omega R_{\text{eff}} - v_x}{\max(|v_x|, |\omega R_{\text{eff}}|, v_{\text{eps}})}$$

- $\lambda = 0$: free rolling; $\lambda < 0$: braking ($\lambda = -1$ locked wheel); $\lambda > 0$: traction.
- **Piecewise model:** Linear rise to $\mu_{\text{peak}} F_z$ at $|\lambda| = \lambda_{\text{opt}}$, followed by linear drop to $\mu_{\text{slide}} F_z$ at $|\lambda| = 1.0$.
- **Optional Pacejka Magic Formula:** $F_x = \text{sign}(\lambda)\,\mu_{\text{peak}} F_z \sin\!\big(C \arctan(B|\lambda| - E(B|\lambda| - \arctan(B|\lambda|)))\big)$.

| Surface Preset | $\mu_{\text{peak}}$ | $\mu_{\text{slide}}$ | $\lambda_{\text{opt}}$ | Pacejka $(B, C, E)$ | Basis |
| :--- | :---: | :---: | :---: | :---: | :--- |
| `dry` | `0.95` | `0.78` | `0.15` | `(11.0, 1.65, 0.25)` | Configurable clean dry asphalt simulation baseline. |
| `wet` | `0.60` | `0.45` | `0.12` | `(13.5, 1.65, 0.35)` | Configurable wet asphalt simulation baseline. |
| `icy` | `0.20` | `0.14` | `0.08` | `(20.0, 1.65, 0.45)` | Configurable low-friction icy road simulation baseline. |
| `split_mu` | Left / Right independent | Left / Right independent | Left / Right independent | Asymmetric lane | E.g. dry left (`fl`, `rl`) and icy right (`fr`, `rr`). |

- **Tyre model limitations:** Pure longitudinal slip only (no lateral force or friction ellipse coupling yet); normal-load sensitivity of $\mu(F_z)$ and tyre relaxation length lag are omitted.

## 5. Explicit Plant Limitations (Phase 1 / Stage 2A–2B Part 1)

1. **Forward-only 1-DOF motion ($v \ge 0$):** Phase 1 models longitudinal forward motion and stops cleanly at $v = 0$ via zero-crossing sub-step interpolation so dissipative braking never reverses the vehicle. Reverse motion and stationary uphill rollback dynamics are deferred until Phase 2 grade-hold refinements.
2. **Rigid point-mass body (no pitch, bounce, or lateral dynamics):** Suspension pitch, vertical heave, and cornering/yaw motion are omitted.
3. **Zero ambient wind:** $F_{\text{drag}}$ assumes vehicle ground speed $v$ equals airspeed ($v_{\text{wind}} = 0$).
4. **Speed-independent $C_{rr}$:** Real tyre rolling resistance increases slightly with speed (standing waves at very high speed) and decreases with tyre warm-up; Phase 1 treats $C_{rr}$ as constant.
5. **No rotational inertia factor ($m_{\text{eff}} = m$):** Rotational inertia of wheels, brake rotors, and powertrain flywheels is omitted in Phase 1 (revisited in Lesson 6 / wheel dynamics extension).
6. **Ideal actuation & unbounded tyre friction in Phase 1:** `tractive_force_n` and `brake_force_n` act instantaneously without $\mu F_z$ tyre saturation or first-order actuator lag $\tau_b, \tau_p$. Those physical limits are introduced explicitly in **Phase 2**.

## 6. Stage 2C Four-Wheel Rotational Dynamics & ABS

Wheel-level upgrade of the plant: four independent wheel speeds $\omega_i$, per-wheel slip ratios $\lambda_i$, per-wheel normal loads $F_{z,i}$ (from Stage 2A load transfer), and per-wheel road surfaces (uniform, or split-$\mu$ left/right).

**Wheel rotational equation** ($\omega > 0$ is the forward-rolling direction):

$$I_w \frac{d\omega_i}{dt} = T_{\text{drive},i} - T_{\text{brake},i} - F_{x,i} R - T_{\text{rr},i}$$

- **Road-force torque sign:** the road force acts at the contact patch, a distance $R$ *below* the axle. A forward force ($F_x > 0$, traction) drags the tread and *decelerates* the wheel's forward rotation, so the term enters with a minus sign. A backward force ($F_x < 0$, braking) spins the wheel forward against the brake.
- **Rolling resistance as wheel torque** (moved out of the body force balance used in Phase 1): $T_{\text{rr},i} = C_{rr} F_{z,i} R \, \text{sign}(\omega_i)$. In free-rolling coastdown the four wheels reproduce Phase 1's $a = -C_{rr} g$ exactly, which is the consistency check between the two models.

**Vehicle longitudinal equation** (road-aligned frame, uphill $\theta > 0$):

$$m \frac{dv}{dt} = \sum_i F_{x,i} - \tfrac{1}{2}\rho C_d A v^2 - m g \sin\theta$$

**Coupling:** $F_{x,i}$ comes from the Stage 2B slip-based tyre model, $\lambda_i = (\omega_i R - v)/\max(|v|, |\omega_i R|, v_{\text{eps}})$. Vehicle and wheels are integrated as one coupled 5-state system $(v, \omega_{fl}, \omega_{fr}, \omega_{rl}, \omega_{rr})$ with classical RK4; normal loads and ABS commands are frozen at the plant step rate (discrete ECU behaviour).

**Default wheel parameters:** $I_w = 1.8\,\text{kg m}^2$, $R = 0.32\,\text{m}$, $v_{\text{eps}} = 0.5\,\text{m/s}$.

**ABS (low-level braking subsystem, NOT part of the ADAS ECU):** per-wheel hysteresis controller on slip magnitude $|\lambda|$:

| Condition | Phase | Action |
| :--- | :--- | :--- |
| $\|\lambda\| > \lambda_{\text{upper}}$ (default 0.17) | `reduce` | dump torque at $200{,}000\,\text{N m/s}$ |
| $\|\lambda\| < \lambda_{\text{lower}}$ (default 0.12) | `rebuild` | ramp torque at $120{,}000\,\text{N m/s}$ |
| otherwise | `hold` | keep commanded torque |

The controller receives only the wheel's slip ratio and the upstream torque demand — never hidden ground-truth vehicle states.

**Stage 2C limitations:**
1. **No yaw/lateral dynamics:** split-$\mu$ produces different left/right forces, but the resulting yaw moment is not modelled (car cannot pull sideways yet).
2. **Wheel speed clamped at $\omega \ge 0$:** a locked wheel cannot spin backwards; vehicle speed clamps at $v \ge 0$.
3. **ABS rates are control-design values,** not calibrated hydraulic hardware constants (brake hydraulics arrive in Stage 2D).
4. **ABS runs at the plant step rate** ($dt$), not at a separate faster/slower ECU clock.
5. **No wheel-speed sensor noise/quantisation** yet (added with the sensor ECU in a later lesson).
6. **Load transfer uses the previous step's acceleration** (one-step lag, quasi-static within each RK4 step).

## 7. Stage 2D Brake Hydraulics & Thermal Brake Fade

- **First-order caliper pressure lag:** $\tau_s \dot{p}_{\text{actual}} + p_{\text{actual}} = p_{\text{cmd}}$, solved exactly via zero-order-hold (ZOH) exponential update (`tau_s = 0.10 s`, `brake_torque_per_bar_nm = 25.0 N·m/bar`).
- **Lumped disc thermal balance:** $C_{\text{disc}} \dot{T} = T_{\text{brake,eff}}|\omega| - UA(T - T_{\text{amb}})$ (`C_disc = 2000 J/K`, `UA = 8 W/K`, `T_amb = 25 °C`), also solved with the exact exponential step.
- **Thermal brake fade:** linear loss above `fade_onset_c = 150 °C` at `fade_rate_per_c = 0.002 /°C`, capped at `max_fade_loss_fraction = 0.80`. Fade acts on **pad–rotor brake torque**, never on tyre–road $\mu$.
- **Limitations:** single lumped thermal mass per wheel, constant $UA$ (no airflow speed dependence), no fluid boiling/vapour lock, no pad wear.

## 8. Actuation ECU (`src/vecu_adas/actuation/`)

- Exact ZOH first-order powertrain lag (`powertrain_tau_s = 0.15 s`); `brake_cmd_tau_s = 0.0` by default when plant Stage 2D hydraulics are enabled (avoids double-lagging).
- Hardware torque saturation (`max_drive_torque_nm = 2400 N·m`, `max_brake_torque_nm = 8000 N·m`), slew-rate limits, brake-over-drive priority override, front/rear bias distribution, watchdog command timeout (`command_timeout_s = 0.25 s`), thermal/fade/saturation/degraded diagnostics, and fault efficiency scaling.

## 9. Sensor ECU & 2-State Kalman Filter (`src/vecu_adas/sensors/`)

- Forward-looking radar model with Gaussian noise, FIFO latency buffer (`latency_s = 0.04 s`), min/max range limits (`0.5–150 m`), random/forced dropout, and range bias fault hooks.
- Ego speed estimate from noisy four-wheel speed average (`noise_std_mps = 0.08 m/s`).
- Pure-Python 2-state linear Kalman filter `[range_m, range_rate_mps]` using a constant relative-velocity motion model with white-noise acceleration covariance $Q$ and coasting up to `max_coast_age_s = 0.50 s` before flagging `track_stale`.

## 10. ADAS ECU: PID, Collision Risk, ACC, AEB, FSM (`src/vecu_adas/adas/`)

- **Strict isolation:** `adas/` never imports `plant/` and never receives hidden ground-truth states. It reads only sanitized Virtual CAN messages.
- Discrete PID speed controller with conditional-integration anti-windup and low-pass filtered derivative.
- Constant-time-gap headway following (`d_des = d_0 + t_h * v_ego`), smoothly min-selected with speed cruising.
- Collision-risk estimator computes closing speed, TTC, and required deceleration $v_{\text{close}}^2 / (2 \max(r - d_{\text{margin}}, 0.05))$ to drive `AEB_WARN`, `AEB_PARTIAL`, and `AEB_FULL` (active even when ACC is off).
- Supervisory FSM modes: `OFF`, `STANDBY`, `ACC_SPEED`, `ACC_FOLLOW`, `AEB_WARN`, `AEB_PARTIAL`, `AEB_FULL`, `FAULT`.

## 11. Virtual CAN Bus (`src/vecu_adas/can/`)

- Standard 11-bit arbitration IDs (lower ID = higher priority): `0x100` (`EGO_CHASSIS`), `0x120` (`ACTUATION_STATUS`), `0x150` (`ADAS_CMD`), `0x200` (`SENSOR_PERCEPTION`), `0x210` (`DRIVER_INPUT`).
- Models propagation + bitrate transmission latency (`500 kbps`, `111 bits/frame`), mailbox delivery, random/selective dropout fault injection, trace logging, and bus utilization statistics.

## 12. Integration, Fault Injection & Timing Analysis (`src/vecu_adas/sim/`, `src/vecu_adas/analysis/`)

- Multi-rate SIL execution: Plant `500 Hz` (`0.002 s`), Actuation/Chassis `100 Hz` (`0.01 s`), Sensor/ADAS `50 Hz` (`0.02 s`).
- Built-in validation scenarios cover ACC cruise, ACC follow braking lead, AEB on dry/wet/icy/split-$\mu$ roads, radar dropout blackout, selective CAN frame drops, and degraded brake efficiency.
- Wall-clock ECU execution times (mean, p95, max in µs) are recorded via `time.perf_counter_ns()`. Real-time host timings are indicative software benchmarks only, not hard real-time embedded ECU WCET guarantees.
