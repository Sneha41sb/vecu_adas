"""Lesson 13 closed-loop SIL simulator linking Plant, Virtual CAN, and ECUs."""

from __future__ import annotations

import time
from dataclasses import dataclass

from vecu_adas.actuation import ActuationCommand, ActuationECU, ActuationStatus
from vecu_adas.adas import AdasConfig, AdasECU, AdasInput, AdasMode, AdasOutput
from vecu_adas.can import (
    CAN_ID_ACTUATION_STATUS,
    CAN_ID_ADAS_CMD,
    CAN_ID_DRIVER_INPUT,
    CAN_ID_EGO_CHASSIS,
    CAN_ID_SENSOR_PERCEPTION,
    BusStats,
    CanBusConfig,
    DriverInputMsg,
    EgoChassisMsg,
    VirtualCanBus,
)
from vecu_adas.plant import FourWheel, FourWheelVehiclePlant, VehicleParameters, WheelParams
from vecu_adas.sensors import EgoSpeedConfig, RadarConfig, SensorECU, SensorOutput

from .scenarios import ScenarioConfig


def _in_window(t: float, window: tuple[float, float] | None) -> bool:
    return window is not None and window[0] <= t <= window[1]


@dataclass(frozen=True)
class StepLog:
    """Logged telemetry for one plant simulation step."""

    time_s: float
    ego_pos_m: float
    ego_speed_mps: float
    ego_accel_mps2: float
    lead_pos_m: float | None
    lead_speed_mps: float | None
    true_range_m: float | None
    raw_range_m: float | None
    filtered_range_m: float | None
    adas_mode: AdasMode
    target_accel_mps2: float
    drive_torque_nm: float
    brake_torque_nm: float
    max_disc_temp_c: float | None
    min_fade_factor: float | None
    abs_active: bool
    wheel_locked: bool
    collision_warning: bool
    aeb_active: bool
    degraded_mode: bool
    radar_dropout_active: bool
    fault_codes: tuple[str, ...]


@dataclass(frozen=True)
class SimulationResult:
    """Complete telemetry, bus statistics, and ECU execution timing samples."""

    scenario_name: str
    logs: list[StepLog]
    can_stats: BusStats
    sensor_exec_us: list[float]
    adas_exec_us: list[float]
    actuation_exec_us: list[float]
    duration_s: float


class ClosedLoopSimulation:
    """Multi-rate SIL runner enforcing ECU isolation via Virtual CAN."""

    def __init__(
        self,
        scenario: ScenarioConfig,
        *,
        vehicle_params: VehicleParameters | None = None,
        wheel_params: WheelParams | None = None,
        adas_config: AdasConfig | None = None,
        sensor_period_s: float = 0.02,
        adas_period_s: float = 0.02,
        actuation_period_s: float = 0.01,
        chassis_period_s: float = 0.01,
        record_can_trace: bool = False,
    ) -> None:
        self.scenario = scenario
        self.sensor_period_s = sensor_period_s
        self.adas_period_s = adas_period_s
        self.actuation_period_s = actuation_period_s
        self.chassis_period_s = chassis_period_s

        params = vehicle_params if vehicle_params is not None else VehicleParameters()
        wparams = wheel_params if wheel_params is not None else WheelParams()

        self.plant = FourWheelVehiclePlant(
            params=params,
            wheel_params=wparams,
            surfaces=scenario.surfaces,
            abs_config=scenario.abs_config,
            hydraulics_config=scenario.hydraulics_config,
            initial_velocity_mps=scenario.initial_ego_speed_mps,
        )
        self.can_bus = VirtualCanBus(
            CanBusConfig(
                base_latency_s=scenario.can_base_latency_s,
                drop_prob=scenario.can_drop_prob,
                seed=scenario.seed + 13,
                record_trace=record_can_trace,
            )
        )
        self.sensor_ecu = SensorECU(
            radar_config=RadarConfig(
                range_noise_std_m=scenario.radar_range_noise_std_m,
                range_rate_noise_std_mps=scenario.radar_range_rate_noise_std_mps,
                latency_s=scenario.radar_latency_s,
                dropout_prob=scenario.radar_dropout_prob,
                seed=scenario.seed,
            ),
            ego_speed_config=EgoSpeedConfig(seed=scenario.seed + 7),
        )
        if adas_config is None:
            adas_config = AdasConfig(
                nominal_mass_kg=params.mass_kg,
                nominal_wheel_radius_m=wparams.radius_m,
                nominal_drag_factor=params.aero_drag_factor,
                nominal_crr=params.rolling_resistance_coeff,
                gravity_mps2=params.gravity_mps2,
            )
        self.adas_ecu = AdasECU(adas_config)
        self.actuation_ecu = ActuationECU()

    def run(self) -> SimulationResult:
        sc = self.scenario
        dt = sc.dt_plant_s
        steps = max(1, int(round(sc.duration_s / dt)))

        logs: list[StepLog] = []
        sensor_us: list[float] = []
        adas_us: list[float] = []
        actuation_us: list[float] = []

        next_chassis = 0.0
        next_sensor = 0.0
        next_adas = 0.0
        next_actuation = 0.0

        last_sensor_out: SensorOutput | None = None
        last_adas_out: AdasOutput | None = None
        last_act_status: ActuationStatus | None = None

        drive_cmd = FourWheel.zeros()
        brake_cmd = FourWheel.zeros()
        prev_v = self.plant.state.velocity_mps
        prev_abs_active = False
        prev_max_temp: float | None = (
            sc.hydraulics_config.T_ambient_c if sc.hydraulics_config is not None else None
        )
        prev_min_fade: float | None = 1.0 if sc.hydraulics_config is not None else None

        # Seed initial driver input on CAN.
        self.can_bus.send(
            CAN_ID_DRIVER_INPUT,
            "HMI",
            DriverInputMsg(
                acc_enabled=sc.acc_enabled,
                acc_set_speed_mps=sc.acc_set_speed_mps,
                time_gap_s=sc.time_gap_s,
                driver_override=False,
            ),
            0.0,
        )

        for k in range(steps):
            t = k * dt
            faults = sc.faults

            # Apply fault injection windows.
            self.sensor_ecu.set_radar_faults(
                range_bias_m=(
                    faults.radar_range_bias_m
                    if _in_window(t, faults.radar_bias_window_s)
                    else 0.0
                ),
                forced_dropout=_in_window(t, faults.radar_dropout_window_s),
            )
            if _in_window(t, faults.can_drop_window_s):
                self.can_bus.set_drop_faults(drop_ids=set(faults.can_drop_ids))
            else:
                self.can_bus.set_drop_faults()
            brake_eff = (
                faults.brake_efficiency_fault
                if _in_window(t, faults.brake_fault_window_s)
                else 1.0
            )
            self.actuation_ecu.set_fault_efficiencies(
                drive_efficiency=faults.drive_efficiency_fault,
                brake_efficiency=brake_eff,
            )

            # True target scene (physical world only — never passed directly to ADAS).
            if sc.lead is not None:
                lead_pos, lead_v = sc.lead.state_at(t)
                true_range = lead_pos - self.plant.state.position_m
                true_rr = lead_v - self.plant.state.velocity_mps
            else:
                lead_pos, lead_v, true_range, true_rr = None, None, None, None

            # 1) Plant-edge chassis gateway broadcast onto CAN
            if t + 1e-12 >= next_chassis:
                next_chassis += self.chassis_period_s
                ws = self.plant.state.wheel_omega_rad_s
                self.can_bus.send(
                    CAN_ID_EGO_CHASSIS,
                    "CHASSIS",
                    EgoChassisMsg(
                        wheel_speeds_rad_s=(ws.fl, ws.fr, ws.rl, ws.rr),
                        max_disc_temp_c=prev_max_temp,
                        min_fade_factor=prev_min_fade,
                        abs_active=prev_abs_active,
                    ),
                    t,
                )
                self.can_bus.send(
                    CAN_ID_DRIVER_INPUT,
                    "HMI",
                    DriverInputMsg(
                        acc_enabled=sc.acc_enabled,
                        acc_set_speed_mps=sc.acc_set_speed_mps,
                        time_gap_s=sc.time_gap_s,
                        driver_override=False,
                    ),
                    t,
                )

            # Deliver queued CAN frames available at time t.
            self.can_bus.deliver(t)

            # 2) Sensor ECU tick (reads chassis wheel speeds from CAN + physical scene)
            if t + 1e-12 >= next_sensor:
                next_sensor += self.sensor_period_s
                chassis_frame = self.can_bus.read_latest(CAN_ID_EGO_CHASSIS)
                if chassis_frame is not None:
                    ws_tuple = chassis_frame.payload.wheel_speeds_rad_s
                else:
                    ws = self.plant.state.wheel_omega_rad_s
                    ws_tuple = (ws.fl, ws.fr, ws.rl, ws.rr)
                t0 = time.perf_counter_ns()
                last_sensor_out = self.sensor_ecu.step(
                    t,
                    self.sensor_period_s,
                    wheel_speeds_rad_s=ws_tuple,
                    wheel_radius_m=self.plant.wheel_params.radius_m,
                    scene_range_m=true_range,
                    scene_range_rate_mps=true_rr,
                )
                sensor_us.append((time.perf_counter_ns() - t0) / 1000.0)
                self.can_bus.send(CAN_ID_SENSOR_PERCEPTION, "SENSOR_ECU", last_sensor_out, t)

            # Deliver newly ready frames.
            self.can_bus.deliver(t)

            # 3) ADAS ECU tick (reads ONLY sanitized CAN mailboxes!)
            if t + 1e-12 >= next_adas:
                next_adas += self.adas_period_s
                sens_frame = self.can_bus.read_latest(CAN_ID_SENSOR_PERCEPTION)
                drv_frame = self.can_bus.read_latest(CAN_ID_DRIVER_INPUT)
                act_frame = self.can_bus.read_latest(CAN_ID_ACTUATION_STATUS)

                if sens_frame is not None:
                    s_msg: SensorOutput = sens_frame.payload
                    ego_v_est = s_msg.ego_speed_est_mps
                    track_valid = s_msg.track_valid
                    track_stale = s_msg.track_stale or (t - sens_frame.rx_time_s > 0.35)
                    filt_r = s_msg.filtered_range_m
                    filt_rr = s_msg.filtered_range_rate_mps
                else:
                    ego_v_est = 0.0
                    track_valid = False
                    track_stale = True
                    filt_r = None
                    filt_rr = None

                d_msg: DriverInputMsg = (
                    drv_frame.payload if drv_frame is not None else DriverInputMsg()
                )
                act_degraded = (
                    act_frame.payload.degraded_mode if act_frame is not None else False
                )
                act_timeout = (
                    act_frame.payload.command_timeout if act_frame is not None else False
                )

                adas_in = AdasInput(
                    timestamp_s=t,
                    ego_speed_est_mps=ego_v_est,
                    track_valid=track_valid,
                    track_stale=track_stale,
                    filtered_range_m=filt_r,
                    filtered_range_rate_mps=filt_rr,
                    acc_enabled=d_msg.acc_enabled,
                    acc_set_speed_mps=d_msg.acc_set_speed_mps,
                    time_gap_s=d_msg.time_gap_s,
                    driver_override=d_msg.driver_override,
                    actuation_degraded=act_degraded,
                    actuation_timeout=act_timeout,
                )
                t0 = time.perf_counter_ns()
                last_adas_out = self.adas_ecu.step(self.adas_period_s, adas_in)
                adas_us.append((time.perf_counter_ns() - t0) / 1000.0)
                self.can_bus.send(CAN_ID_ADAS_CMD, "ADAS_ECU", last_adas_out, t)

            # Deliver newly ready frames.
            self.can_bus.deliver(t)

            # 4) Actuation ECU tick (reads ADAS cmd + chassis feedback from CAN)
            if t + 1e-12 >= next_actuation:
                next_actuation += self.actuation_period_s
                cmd_frame = self.can_bus.read_latest(CAN_ID_ADAS_CMD)
                chassis_frame = self.can_bus.read_latest(CAN_ID_EGO_CHASSIS)

                if cmd_frame is not None:
                    a_msg: AdasOutput = cmd_frame.payload
                    act_cmd: ActuationCommand | None = ActuationCommand(
                        drive_torque_demand_nm=a_msg.drive_torque_demand_nm,
                        brake_torque_demand_nm=a_msg.brake_torque_demand_nm,
                        valid=True,
                    )
                else:
                    act_cmd = None

                c_msg: EgoChassisMsg | None = (
                    chassis_frame.payload if chassis_frame is not None else None
                )
                t0 = time.perf_counter_ns()
                last_act_status = self.actuation_ecu.step(
                    self.actuation_period_s,
                    act_cmd,
                    max_disc_temp_c=c_msg.max_disc_temp_c if c_msg is not None else None,
                    min_fade_factor=c_msg.min_fade_factor if c_msg is not None else None,
                    abs_active=c_msg.abs_active if c_msg is not None else False,
                )
                actuation_us.append((time.perf_counter_ns() - t0) / 1000.0)
                self.can_bus.send(CAN_ID_ACTUATION_STATUS, "ACTUATION_ECU", last_act_status, t)

                dt_q = last_act_status.drive_torques_nm
                bt_q = last_act_status.brake_torques_nm
                drive_cmd = FourWheel(dt_q.fl, dt_q.fr, dt_q.rl, dt_q.rr)
                brake_cmd = FourWheel(bt_q.fl, bt_q.fr, bt_q.rl, bt_q.rr)

            # 5) Advance physical vehicle plant
            step_res = self.plant.step(
                dt,
                brake_torque_demand_nm=brake_cmd,
                drive_torque_nm=drive_cmd,
                road_grade_rad=sc.road_grade_rad,
            )
            ego_v = step_res.state.velocity_mps
            ego_accel = (ego_v - prev_v) / dt
            prev_v = ego_v

            prev_abs_active = bool(
                step_res.abs_phase is not None
                and any(p != "hold" for p in step_res.abs_phase.values())
            )
            prev_max_temp = (
                max(step_res.disc_temperature_c)
                if step_res.disc_temperature_c is not None
                else None
            )
            prev_min_fade = (
                min(step_res.fade_factor) if step_res.fade_factor is not None else None
            )
            wheel_locked = any(step_res.locked_wheel)

            logs.append(
                StepLog(
                    time_s=step_res.state.time_s,
                    ego_pos_m=step_res.state.position_m,
                    ego_speed_mps=ego_v,
                    ego_accel_mps2=ego_accel,
                    lead_pos_m=lead_pos,
                    lead_speed_mps=lead_v,
                    true_range_m=true_range,
                    raw_range_m=last_sensor_out.raw_range_m if last_sensor_out else None,
                    filtered_range_m=last_sensor_out.filtered_range_m if last_sensor_out else None,
                    adas_mode=last_adas_out.mode if last_adas_out else "OFF",
                    target_accel_mps2=last_adas_out.target_accel_mps2 if last_adas_out else 0.0,
                    drive_torque_nm=last_act_status.total_drive_torque_nm if last_act_status else 0.0,
                    brake_torque_nm=last_act_status.total_brake_torque_nm if last_act_status else 0.0,
                    max_disc_temp_c=prev_max_temp,
                    min_fade_factor=prev_min_fade,
                    abs_active=prev_abs_active,
                    wheel_locked=wheel_locked,
                    collision_warning=last_adas_out.collision_warning if last_adas_out else False,
                    aeb_active=last_adas_out.aeb_active if last_adas_out else False,
                    degraded_mode=last_act_status.degraded_mode if last_act_status else False,
                    radar_dropout_active=(
                        last_sensor_out.radar_dropout_active if last_sensor_out else False
                    ),
                    fault_codes=last_act_status.fault_codes if last_act_status else (),
                )
            )

        return SimulationResult(
            scenario_name=sc.name,
            logs=logs,
            can_stats=self.can_bus.stats(sc.duration_s),
            sensor_exec_us=sensor_us,
            adas_exec_us=adas_us,
            actuation_exec_us=actuation_us,
            duration_s=sc.duration_s,
        )
