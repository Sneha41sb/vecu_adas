"""Closed-loop Software-in-the-Loop simulation and fault injection package."""

from .scenarios import FaultConfig, LeadVehicleProfile, ScenarioConfig, builtin_scenarios
from .simulation import ClosedLoopSimulation, SimulationResult, StepLog

__all__ = [
    "ClosedLoopSimulation",
    "FaultConfig",
    "LeadVehicleProfile",
    "ScenarioConfig",
    "SimulationResult",
    "StepLog",
    "builtin_scenarios",
]
