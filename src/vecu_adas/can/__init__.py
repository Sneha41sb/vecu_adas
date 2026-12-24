"""Virtual CAN package: message IDs, arbitration, latency, dropouts, and bus trace."""

from .bus import BusStats, CanBusConfig, CanFrame, VirtualCanBus
from .signals import (
    CAN_ID_ADAS_CMD,
    CAN_ID_ACTUATION_STATUS,
    CAN_ID_DRIVER_INPUT,
    CAN_ID_EGO_CHASSIS,
    CAN_ID_SENSOR_PERCEPTION,
    DriverInputMsg,
    EgoChassisMsg,
)

__all__ = [
    "BusStats",
    "CAN_ID_ACTUATION_STATUS",
    "CAN_ID_ADAS_CMD",
    "CAN_ID_DRIVER_INPUT",
    "CAN_ID_EGO_CHASSIS",
    "CAN_ID_SENSOR_PERCEPTION",
    "CanBusConfig",
    "CanFrame",
    "DriverInputMsg",
    "EgoChassisMsg",
    "VirtualCanBus",
]
