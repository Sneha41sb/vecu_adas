"""Lesson 11 forward-looking automotive radar sensor model.

Simulates realistic sensor imperfections:
- Gaussian range and range-rate measurement noise
- Configurable sensor processing latency (FIFO delay buffer)
- Random packet dropouts and deterministic fault-injection dropout windows
- Optional range bias fault
- Min/max detection range limits
"""

from __future__ import annotations

import collections
import random
from dataclasses import dataclass


@dataclass(frozen=True)
class RadarConfig:
    """Parameters of the simulated forward radar sensor."""

    min_range_m: float = 0.5
    max_range_m: float = 150.0
    range_noise_std_m: float = 0.6
    range_rate_noise_std_mps: float = 0.35
    latency_s: float = 0.04
    dropout_prob: float = 0.0
    seed: int = 42

    def __post_init__(self) -> None:
        if self.min_range_m < 0.0 or self.max_range_m <= self.min_range_m:
            raise ValueError("Require 0 <= min_range_m < max_range_m")
        if self.range_noise_std_m < 0.0:
            raise ValueError("range_noise_std_m must be non-negative")
        if self.range_rate_noise_std_mps < 0.0:
            raise ValueError("range_rate_noise_std_mps must be non-negative")
        if self.latency_s < 0.0:
            raise ValueError("latency_s must be non-negative")
        if not (0.0 <= self.dropout_prob <= 1.0):
            raise ValueError("dropout_prob must lie in [0, 1]")


@dataclass(frozen=True)
class RadarMeasurement:
    """One raw (possibly delayed) radar measurement sample."""

    valid: bool
    range_m: float
    range_rate_mps: float
    capture_time_s: float
    arrival_time_s: float


class RadarSensor:
    """Noisy, delayed forward-looking radar with dropout and bias fault hooks."""

    def __init__(self, config: RadarConfig | None = None) -> None:
        self.config = config if config is not None else RadarConfig()
        self._rng = random.Random(self.config.seed)
        self._queue: collections.deque[RadarMeasurement] = collections.deque()
        self._range_bias_m = 0.0
        self._forced_dropout = False

    def set_faults(
        self,
        *,
        range_bias_m: float = 0.0,
        forced_dropout: bool = False,
    ) -> None:
        """Apply or clear sensor bias / total blackout faults."""
        self._range_bias_m = float(range_bias_m)
        self._forced_dropout = bool(forced_dropout)

    def reset(self) -> None:
        self._rng = random.Random(self.config.seed)
        self._queue.clear()
        self._range_bias_m = 0.0
        self._forced_dropout = False

    def measure(
        self,
        time_s: float,
        true_range_m: float | None,
        true_range_rate_mps: float | None,
    ) -> RadarMeasurement | None:
        """Sample the physical scene and emit any measurement whose latency elapsed."""
        cfg = self.config

        in_range = (
            true_range_m is not None
            and true_range_rate_mps is not None
            and cfg.min_range_m <= true_range_m <= cfg.max_range_m
        )
        dropped = self._forced_dropout or (
            cfg.dropout_prob > 0.0 and self._rng.random() < cfg.dropout_prob
        )

        if in_range and not dropped:
            noisy_r = (
                float(true_range_m)
                + self._range_bias_m
                + (
                    self._rng.gauss(0.0, cfg.range_noise_std_m)
                    if cfg.range_noise_std_m > 0.0
                    else 0.0
                )
            )
            noisy_rr = float(true_range_rate_mps) + (
                self._rng.gauss(0.0, cfg.range_rate_noise_std_mps)
                if cfg.range_rate_noise_std_mps > 0.0
                else 0.0
            )
            sample = RadarMeasurement(
                valid=True,
                range_m=max(0.0, noisy_r),
                range_rate_mps=noisy_rr,
                capture_time_s=time_s,
                arrival_time_s=time_s + cfg.latency_s,
            )
            self._queue.append(sample)

        # Deliver the latest measurement whose arrival time has passed.
        delivered: RadarMeasurement | None = None
        while self._queue and self._queue[0].arrival_time_s <= time_s + 1e-12:
            delivered = self._queue.popleft()
        return delivered
