"""V404.11.3 - Power monitor unit tests."""

import subprocess
import threading
import unittest
from unittest.mock import MagicMock, patch

from src.control.power_monitor import (
    PowerMonitor,
    read_power_status,
)


class PowerMonitorTests(unittest.TestCase):
    def setUp(self):
        self.callback = MagicMock()
        self.reader = MagicMock(return_value=0)

        self.monitor = PowerMonitor(
            on_fault=self.callback,
            reader=self.reader,
            interval_s=0.01,
        )

        self.addCleanup(self.monitor.stop)

    def test_normal_power(self):
        self.assertTrue(self.monitor.check_once())
        self.callback.assert_not_called()

    def test_initial_status_not_healthy(self):
        self.assertFalse(self.monitor.status()["healthy"])

    def test_current_undervoltage(self):
        self.reader.return_value = 0x1

        self.assertFalse(self.monitor.check_once())
        self.callback.assert_called_once()

    def test_historical_undervoltage(self):
        self.reader.return_value = 0x10000

        self.assertFalse(self.monitor.check_once())

        self.assertEqual(
            self.monitor.status()["last_flags"],
            "0x10000",
        )

    def test_incident_0x50000(self):
        self.reader.return_value = 0x50000

        self.assertFalse(self.monitor.check_once())

        self.assertEqual(
            self.monitor.status()["fault"],
            "POWER_FAULT: 0x50000",
        )

    def test_fault_latched(self):
        self.reader.return_value = 0x50000
        self.monitor.check_once()

        self.reader.return_value = 0

        self.assertFalse(self.monitor.check_once())
        self.assertFalse(self.monitor.status()["healthy"])

        self.callback.assert_called_once()

    def test_reader_failure(self):
        self.reader.side_effect = RuntimeError("Read failure")

        self.assertFalse(self.monitor.check_once())
        self.callback.assert_called_once()

    def test_reader_timeout(self):
        self.reader.side_effect = subprocess.TimeoutExpired("vcgencmd", 0.25)

        self.assertFalse(self.monitor.check_once())
        self.callback.assert_called_once()

    def test_invalid_flags(self):
        self.reader.return_value = "0x0"

        self.assertFalse(self.monitor.check_once())

    def test_start_rejects_power_fault(self):
        self.reader.return_value = 0x50000

        with self.assertRaises(RuntimeError):
            self.monitor.start()

    def test_periodic_fault_detection(self):
        detected = threading.Event()

        self.callback.side_effect = lambda reason: detected.set()

        self.reader.side_effect = [0, 0, 0x50000]

        self.monitor.start()

        self.assertTrue(detected.wait(1))

        self.monitor.stop()

        self.assertFalse(self.monitor.status()["healthy"])

        self.callback.assert_called_once()

    def test_controlled_shutdown(self):
        self.monitor.start()
        self.monitor.stop()

        self.assertFalse(self.monitor.status()["running"])

    def test_invalid_interval(self):
        with self.assertRaises(ValueError):
            PowerMonitor(
                on_fault=self.callback,
                interval_s=1,
            )

    @patch("src.control.power_monitor.subprocess.run")
    def test_parse_valid_response(self, run):
        run.return_value.stdout = "throttled=0x50000\n"

        self.assertEqual(read_power_status(), 0x50000)

    @patch("src.control.power_monitor.subprocess.run")
    def test_parse_invalid_response(self, run):
        run.return_value.stdout = "unknown"

        with self.assertRaises(ValueError):
            read_power_status()


if __name__ == "__main__":
    unittest.main()
