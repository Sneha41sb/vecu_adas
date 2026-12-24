"""Stage 6 tests for Virtual CAN arbitration, latency, and drop faults (Lesson 12)."""

from __future__ import annotations

import pathlib
import sys
import unittest

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1] / "src"))

from vecu_adas.can import (
    CAN_ID_ADAS_CMD,
    CAN_ID_EGO_CHASSIS,
    CAN_ID_SENSOR_PERCEPTION,
    CanBusConfig,
    VirtualCanBus,
)


class TestVirtualCanBus(unittest.TestCase):
    def test_priority_arbitration_orders_lower_id_first(self) -> None:
        bus = VirtualCanBus(CanBusConfig(base_latency_s=0.002, record_trace=True))
        bus.send(CAN_ID_SENSOR_PERCEPTION, "SENSOR", "low", 0.0)
        bus.send(CAN_ID_ADAS_CMD, "ADAS", "mid", 0.0)
        bus.send(CAN_ID_EGO_CHASSIS, "CHASSIS", "high", 0.0)

        # Not yet delivered before latency elapses
        self.assertEqual(bus.deliver(0.001), [])
        delivered = bus.deliver(0.010)
        self.assertEqual(
            [f.arb_id for f in delivered],
            [CAN_ID_EGO_CHASSIS, CAN_ID_ADAS_CMD, CAN_ID_SENSOR_PERCEPTION],
        )
        self.assertEqual(bus.read_latest(CAN_ID_ADAS_CMD).payload, "mid")

    def test_selective_drop_fault_and_stats(self) -> None:
        bus = VirtualCanBus(CanBusConfig(base_latency_s=0.001))
        bus.set_drop_faults(drop_ids={CAN_ID_SENSOR_PERCEPTION})
        self.assertFalse(bus.send(CAN_ID_SENSOR_PERCEPTION, "SENSOR", "x", 0.0))
        self.assertTrue(bus.send(CAN_ID_ADAS_CMD, "ADAS", "y", 0.0))
        bus.deliver(0.01)
        stats = bus.stats(0.01)
        self.assertEqual(stats.tx_count, 2)
        self.assertEqual(stats.rx_count, 1)
        self.assertEqual(stats.dropped_count, 1)
        self.assertAlmostEqual(stats.drop_rate, 0.5)

    def test_invalid_arb_id_rejected(self) -> None:
        bus = VirtualCanBus()
        with self.assertRaises(ValueError):
            bus.send(0x900, "ECU", "bad", 0.0)


if __name__ == "__main__":
    unittest.main()
