"""Lesson 13 scenario definitions and fault-injection profiles."""

from __future__ import annotations

from dataclasses import dataclass, field

from vecu_adas.plant import AbsConfig, FourWheelSurface, HydraulicsConfig


@dataclass(frozen=True)
class LeadVehicleProfile:
    """Kinematic profile of the lead target vehicle (None = empty road)."""

    initial_gap_m: float = 50.0
    initial_speed_mps: float = 20.0
    brake_start_s: float | None = None
    brake_decel_mps2: float = 0.0
    brake_duration_s: float = 10.0

    def state_at(self, time_s: float) -> tuple[float, float]:
        """Return (position_m, speed_mps) of the lead vehicle at ``time_s``."""
        pos = self.initial_gap_m
        v = self.initial_speed_mps
        if self.brake_start_s is None or self.brake_decel_mps2 <= 0.0:
            return pos + v * time_s, v

        t_b0 = self.brake_start_s
        t_b1 = t_b0 + self.brake_duration_s
        a = self.brake_decel_mps2

        if time_s <= t_b0:
            return pos + v * time_s, v

        pos_b0 = pos + v * t_b0
        dt = min(time_s, t_b1) - t_b0
        t_stop = v / a if a > 0.0 else float("inf")

        if dt <= t_stop:
            pos_mid = pos_b0 + v * dt - 0.5 * a * dt * dt
            v_mid = v - a * dt
        else:
            pos_mid = pos_b0 + 0.5 * v * t_stop
            v_mid = 0.0

        if time_s > t_b1:
            pos_mid += v_mid * (time_s - t_b1)
        return pos_mid, max(0.0, v_mid)


@dataclass(frozen=True)
class FaultConfig:
    """Fault-injection windows applied during a closed-loop run."""

    radar_dropout_window_s: tuple[float, float] | None = None
    radar_range_bias_m: float = 0.0
    radar_bias_window_s: tuple[float, float] | None = None
    can_drop_window_s: tuple[float, float] | None = None
    can_drop_ids: tuple[int, ...] = ()
    brake_efficiency_fault: float = 1.0
    brake_fault_window_s: tuple[float, float] | None = None
    drive_efficiency_fault: float = 1.0


@dataclass(frozen=True)
class ScenarioConfig:
    """Complete configuration for one closed-loop SIL scenario."""

    name: str
    duration_s: float = 12.0
    dt_plant_s: float = 0.002
    initial_ego_speed_mps: float = 20.0
    acc_enabled: bool = True
    acc_set_speed_mps: float = 25.0
    time_gap_s: float = 1.6
    road_grade_rad: float = 0.0
    surfaces: FourWheelSurface = field(default_factory=lambda: FourWheelSurface.uniform("dry"))
    abs_config: AbsConfig | None = field(default_factory=AbsConfig)
    hydraulics_config: HydraulicsConfig | None = field(default_factory=HydraulicsConfig)
    lead: LeadVehicleProfile | None = None
    faults: FaultConfig = field(default_factory=FaultConfig)
    radar_latency_s: float = 0.04
    radar_dropout_prob: float = 0.0
    radar_range_noise_std_m: float = 0.5
    radar_range_rate_noise_std_mps: float = 0.3
    can_base_latency_s: float = 0.002
    can_drop_prob: float = 0.0
    seed: int = 42


def builtin_scenarios() -> dict[str, ScenarioConfig]:
    """Curated validation suite covering ACC, AEB, surfaces, and fault injection."""
    from vecu_adas.can import CAN_ID_SENSOR_PERCEPTION

    return {
        "acc_cruise": ScenarioConfig(
            name="acc_cruise",
            duration_s=15.0,
            initial_ego_speed_mps=15.0,
            acc_enabled=True,
            acc_set_speed_mps=25.0,
            lead=None,
        ),
        "acc_uphill_grade": ScenarioConfig(
            name="acc_uphill_grade",
            duration_s=18.0,
            initial_ego_speed_mps=20.0,
            acc_enabled=True,
            acc_set_speed_mps=25.0,
            road_grade_rad=0.0872665,  # +5 deg uphill
            lead=None,
        ),
        "downhill_brake_fade": ScenarioConfig(
            name="downhill_brake_fade",
            duration_s=28.0,
            initial_ego_speed_mps=22.0,
            acc_enabled=True,
            acc_set_speed_mps=20.0,
            road_grade_rad=-0.122173,  # -7 deg downhill sustained braking
            lead=None,
        ),
        "acc_follow_lead_braking": ScenarioConfig(
            name="acc_follow_lead_braking",
            duration_s=14.0,
            initial_ego_speed_mps=22.0,
            acc_enabled=True,
            acc_set_speed_mps=25.0,
            time_gap_s=1.6,
            lead=LeadVehicleProfile(
                initial_gap_m=40.0,
                initial_speed_mps=22.0,
                brake_start_s=2.0,
                brake_decel_mps2=3.0,
                brake_duration_s=4.0,
            ),
        ),
        "aeb_stationary_dry": ScenarioConfig(
            name="aeb_stationary_dry",
            duration_s=8.0,
            initial_ego_speed_mps=18.0,
            acc_enabled=False,
            lead=LeadVehicleProfile(initial_gap_m=45.0, initial_speed_mps=0.0),
            surfaces=FourWheelSurface.uniform("dry"),
        ),
        "aeb_stationary_wet": ScenarioConfig(
            name="aeb_stationary_wet",
            duration_s=9.0,
            initial_ego_speed_mps=18.0,
            acc_enabled=False,
            lead=LeadVehicleProfile(initial_gap_m=55.0, initial_speed_mps=0.0),
            surfaces=FourWheelSurface.uniform("wet"),
        ),
        "aeb_stationary_icy": ScenarioConfig(
            name="aeb_stationary_icy",
            duration_s=12.0,
            initial_ego_speed_mps=12.0,
            acc_enabled=False,
            lead=LeadVehicleProfile(initial_gap_m=60.0, initial_speed_mps=0.0),
            surfaces=FourWheelSurface.uniform("icy"),
        ),
        "aeb_radar_dropout": ScenarioConfig(
            name="aeb_radar_dropout",
            duration_s=8.0,
            initial_ego_speed_mps=16.0,
            acc_enabled=False,
            lead=LeadVehicleProfile(initial_gap_m=45.0, initial_speed_mps=0.0),
            faults=FaultConfig(radar_dropout_window_s=(1.0, 1.35)),
        ),
        "aeb_can_drop": ScenarioConfig(
            name="aeb_can_drop",
            duration_s=8.0,
            initial_ego_speed_mps=16.0,
            acc_enabled=False,
            lead=LeadVehicleProfile(initial_gap_m=45.0, initial_speed_mps=0.0),
            faults=FaultConfig(
                can_drop_window_s=(0.8, 1.15),
                can_drop_ids=(CAN_ID_SENSOR_PERCEPTION,),
            ),
        ),
        "aeb_split_mu": ScenarioConfig(
            name="aeb_split_mu",
            duration_s=9.0,
            initial_ego_speed_mps=16.0,
            acc_enabled=False,
            lead=LeadVehicleProfile(initial_gap_m=55.0, initial_speed_mps=0.0),
            surfaces=FourWheelSurface.split_mu(left="dry", right="icy"),
        ),
        "aeb_radar_bias": ScenarioConfig(
            name="aeb_radar_bias",
            duration_s=8.0,
            initial_ego_speed_mps=16.0,
            acc_enabled=False,
            lead=LeadVehicleProfile(initial_gap_m=45.0, initial_speed_mps=0.0),
            faults=FaultConfig(
                radar_range_bias_m=6.0,
                radar_bias_window_s=(0.5, 4.0),
            ),
        ),
        "aeb_brake_degraded": ScenarioConfig(
            name="aeb_brake_degraded",
            duration_s=9.0,
            initial_ego_speed_mps=16.0,
            acc_enabled=False,
            lead=LeadVehicleProfile(initial_gap_m=55.0, initial_speed_mps=0.0),
            faults=FaultConfig(
                brake_efficiency_fault=0.65,
                brake_fault_window_s=(0.5, 9.0),
            ),
        ),
    }
