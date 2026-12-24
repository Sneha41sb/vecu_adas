"""Lesson 12 Virtual CAN bus with priority arbitration, latency, dropouts, and logging."""

from __future__ import annotations

import collections
import random
from dataclasses import dataclass
from typing import Any


@dataclass(frozen=True)
class CanBusConfig:
    """Virtual CAN bus timing and fault parameters.

    Attributes:
        base_latency_s: Minimum frame propagation delay [s].
        bitrate_bps: Nominal CAN bitrate (500 kbps typical HS-CAN).
        frame_bits: Approximate bits per classic CAN frame (header+8B+CRC+EOF).
        drop_prob: Independent random frame drop probability [0, 1].
        seed: PRNG seed for reproducible drop simulation.
        record_trace: Whether to append delivered frames to the bus trace log.
    """

    base_latency_s: float = 0.002
    bitrate_bps: float = 500_000.0
    frame_bits: int = 111
    drop_prob: float = 0.0
    seed: int = 7
    record_trace: bool = False

    def __post_init__(self) -> None:
        if self.base_latency_s < 0.0:
            raise ValueError("base_latency_s must be non-negative")
        if self.bitrate_bps <= 0.0:
            raise ValueError("bitrate_bps must be positive")
        if self.frame_bits <= 0:
            raise ValueError("frame_bits must be positive")
        if not (0.0 <= self.drop_prob <= 1.0):
            raise ValueError("drop_prob must lie in [0, 1]")


@dataclass(frozen=True)
class CanFrame:
    """One virtual CAN frame with arbitration ID, timing metadata, and payload."""

    arb_id: int
    sender: str
    payload: Any
    tx_time_s: float
    rx_time_s: float
    seq: int


@dataclass(frozen=True)
class BusStats:
    """Aggregate Virtual CAN health and timing statistics."""

    tx_count: int
    rx_count: int
    dropped_count: int
    drop_rate: float
    avg_latency_s: float
    max_latency_s: float
    utilization_est: float


class VirtualCanBus:
    """Deterministic priority-arbitrated Virtual CAN bus linking ECUs.

    Lower ``arb_id`` wins bus arbitration when multiple frames are queued at
    the same instant, mirroring classic CAN bitwise arbitration.
    """

    def __init__(self, config: CanBusConfig | None = None) -> None:
        self.config = config if config is not None else CanBusConfig()
        self._rng = random.Random(self.config.seed)
        self._in_flight: list[CanFrame] = []
        self._mailboxes: dict[int, CanFrame] = {}
        self._trace: list[CanFrame] = []
        self._seq_by_id: dict[int, int] = collections.defaultdict(int)
        self._tx_count = 0
        self._rx_count = 0
        self._dropped_count = 0
        self._latency_sum_s = 0.0
        self._max_latency_s = 0.0
        self._forced_drop_ids: set[int] = set()
        self._drop_all = False

    @property
    def trace(self) -> list[CanFrame]:
        return list(self._trace)

    def set_drop_faults(
        self,
        *,
        drop_ids: set[int] | None = None,
        drop_all: bool = False,
    ) -> None:
        """Inject selective or total CAN frame dropout faults."""
        self._forced_drop_ids = set(drop_ids) if drop_ids is not None else set()
        self._drop_all = bool(drop_all)

    def reset(self) -> None:
        self._rng = random.Random(self.config.seed)
        self._in_flight.clear()
        self._mailboxes.clear()
        self._trace.clear()
        self._seq_by_id.clear()
        self._tx_count = 0
        self._rx_count = 0
        self._dropped_count = 0
        self._latency_sum_s = 0.0
        self._max_latency_s = 0.0
        self._forced_drop_ids.clear()
        self._drop_all = False

    def send(self, arb_id: int, sender: str, payload: Any, tx_time_s: float) -> bool:
        """Queue a CAN frame for transmission. Returns False if dropped."""
        if not (0 <= arb_id <= 0x7FF):
            raise ValueError(f"Standard 11-bit CAN arb_id required in [0, 0x7FF], got {arb_id}")

        self._tx_count += 1
        seq = self._seq_by_id[arb_id]
        self._seq_by_id[arb_id] = seq + 1

        forced = self._drop_all or (arb_id in self._forced_drop_ids)
        random_drop = self.config.drop_prob > 0.0 and self._rng.random() < self.config.drop_prob
        if forced or random_drop:
            self._dropped_count += 1
            return False

        # Compute transmission time + priority-ordered queueing latency.
        frame_tx_time = self.config.frame_bits / self.config.bitrate_bps
        delay = self.config.base_latency_s + frame_tx_time
        rx_time = tx_time_s + delay
        frame = CanFrame(
            arb_id=arb_id,
            sender=sender,
            payload=payload,
            tx_time_s=tx_time_s,
            rx_time_s=rx_time,
            seq=seq,
        )
        self._in_flight.append(frame)
        return True

    def deliver(self, now_s: float) -> list[CanFrame]:
        """Deliver all frames whose arrival time <= ``now_s``, ordered by priority."""
        ready: list[CanFrame] = []
        pending: list[CanFrame] = []
        for frame in self._in_flight:
            if frame.rx_time_s <= now_s + 1e-12:
                ready.append(frame)
            else:
                pending.append(frame)
        self._in_flight = pending

        # Classic CAN arbitration order: earliest rx_time, then lowest arb_id, then seq.
        ready.sort(key=lambda f: (f.rx_time_s, f.arb_id, f.seq))
        for frame in ready:
            self._mailboxes[frame.arb_id] = frame
            self._rx_count += 1
            latency = max(0.0, frame.rx_time_s - frame.tx_time_s)
            self._latency_sum_s += latency
            if latency > self._max_latency_s:
                self._max_latency_s = latency
            if self.config.record_trace:
                self._trace.append(frame)
        return ready

    def read_latest(self, arb_id: int) -> CanFrame | None:
        """Read the latest delivered frame stored in the mailbox for ``arb_id``."""
        return self._mailboxes.get(arb_id)

    def stats(self, sim_duration_s: float) -> BusStats:
        drop_rate = self._dropped_count / self._tx_count if self._tx_count > 0 else 0.0
        avg_lat = self._latency_sum_s / self._rx_count if self._rx_count > 0 else 0.0
        util = 0.0
        if sim_duration_s > 0.0:
            bits_sent = self._tx_count * self.config.frame_bits
            util = min(1.0, bits_sent / (self.config.bitrate_bps * sim_duration_s))
        return BusStats(
            tx_count=self._tx_count,
            rx_count=self._rx_count,
            dropped_count=self._dropped_count,
            drop_rate=drop_rate,
            avg_latency_s=avg_lat,
            max_latency_s=self._max_latency_s,
            utilization_est=util,
        )
