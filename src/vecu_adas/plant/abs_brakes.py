"""Stage 2C anti-lock brake slip controller (low-level braking subsystem).

ABS belongs to the low-level braking subsystem of the vehicle plant, NOT to
the ADAS ECU. It modulates the *commanded* brake torque of one wheel so the
wheel stays out of deep slip (lock-up), where the piecewise tyre model says
braking force decays toward ``mu_slide * Fz``.

Control law (hysteresis band around the slip magnitude |lambda|):

- |lambda| > slip_upper  -> "reduce": dump brake torque at ``dump_rate``
- |lambda| < slip_lower  -> "rebuild": ramp torque back up at ``rebuild_rate``
- otherwise              -> "hold": keep current commanded torque

The controller never sees hidden vehicle ground truth: it only receives the
wheel's slip ratio (which a real ECU derives from wheel-speed sensors) and
the driver/ADAS brake torque demand.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Literal

AbsPhase = Literal["hold", "reduce", "rebuild"]


@dataclass(frozen=True)
class AbsConfig:
    """Hysteresis thresholds and hydraulic ramp rates for one ABS channel.

    Attributes:
        slip_upper: Slip magnitude above which brake torque is dumped [-].
        slip_lower: Slip magnitude below which brake torque is rebuilt [-].
        dump_rate_nm_per_s: Brake torque dump rate when over-slipping [N*m/s].
        rebuild_rate_nm_per_s: Brake torque rebuild rate when under-slipping [N*m/s].
    """

    slip_upper: float = 0.17
    slip_lower: float = 0.12
    dump_rate_nm_per_s: float = 200_000.0
    rebuild_rate_nm_per_s: float = 120_000.0

    def __post_init__(self) -> None:
        if not (0.0 < self.slip_lower < self.slip_upper < 1.0):
            raise ValueError(
                "Require 0 < slip_lower < slip_upper < 1, got "
                f"lower={self.slip_lower}, upper={self.slip_upper}"
            )
        if self.dump_rate_nm_per_s <= 0.0:
            raise ValueError(
                f"dump_rate_nm_per_s must be positive, got {self.dump_rate_nm_per_s}"
            )
        if self.rebuild_rate_nm_per_s <= 0.0:
            raise ValueError(
                f"rebuild_rate_nm_per_s must be positive, got {self.rebuild_rate_nm_per_s}"
            )


class AbsWheelController:
    """Rate-limited hysteresis ABS controller for a single wheel."""

    def __init__(self, config: AbsConfig) -> None:
        self.config = config
        self._commanded_nm = 0.0
        self._phase: AbsPhase = "hold"

    @property
    def commanded_torque_nm(self) -> float:
        """Currently commanded brake torque [N*m]."""
        return self._commanded_nm

    @property
    def phase(self) -> AbsPhase:
        """Current ABS channel state ('hold', 'reduce', or 'rebuild')."""
        return self._phase

    def step(self, demand_nm: float, slip_ratio: float, dt_s: float) -> tuple[float, AbsPhase]:
        """Update the ABS channel for one control period.

        Args:
            demand_nm: Upstream brake torque demand for this wheel [N*m] (>= 0).
            slip_ratio: Signed slip ratio lambda of this wheel in [-1, 1].
            dt_s: Control period [s] (> 0).

        Returns:
            (commanded_torque_nm, phase) after the update.
        """
        if dt_s <= 0.0:
            raise ValueError(f"dt_s must be positive, got {dt_s}")
        if demand_nm < 0.0:
            raise ValueError(f"demand_nm must be non-negative, got {demand_nm}")

        if demand_nm <= 0.0:
            # No braking requested: channel vents to zero torque.
            self._commanded_nm = 0.0
            self._phase = "hold"
            return self._commanded_nm, self._phase

        s = abs(slip_ratio)

        if s > self.config.slip_upper:
            # Over-slipping: dump brake torque quickly.
            self._commanded_nm = max(0.0, self._commanded_nm - self.config.dump_rate_nm_per_s * dt_s)
            self._phase = "reduce"
        elif s < self.config.slip_lower:
            # Under-slipping: ramp brake torque back up.
            self._commanded_nm = min(
                demand_nm, self._commanded_nm + self.config.rebuild_rate_nm_per_s * dt_s
            )
            self._phase = "rebuild"
        else:
            # In the safe band: hold current commanded torque,
            # but never exceed the upstream demand.
            self._commanded_nm = min(self._commanded_nm, demand_nm)
            self._phase = "hold"

        return self._commanded_nm, self._phase
