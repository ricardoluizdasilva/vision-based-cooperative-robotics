"""EXP26A - Executor contract tests."""

import copy
import json
import unittest

from pathlib import Path

from src.execution.models import MotorCommand
from src.execution.simulated import SimulatedExecutor


ROOT = Path(__file__).resolve().parents[2]


class FakeClock:

    def __init__(self):

        self.now_ns = 10_000_000_000

    def __call__(self):

        return self.now_ns

    def advance(self, milliseconds):

        self.now_ns += milliseconds * 1_000_000


class ExecutorTests(unittest.TestCase):

    def setUp(self):

        self.config = json.loads(
            (
                ROOT /
                "config/execution/executors_v407.json"
            ).read_text()
        )

        self.clock = FakeClock()

        self.thymio = SimulatedExecutor(
            "0", self.config, self.clock
        )

        self.keyestudio = SimulatedExecutor(
            "1", self.config, self.clock
        )

        self.thymio_command = MotorCommand(
            "T1", "0", 100, 100, 500
        )

        self.keyestudio_command = MotorCommand(
            "K1", "1", 30, 30, 100
        )

    def prepare(self, executor):

        executor.connect()
        executor.heartbeat()
        executor.arm()

    def test_01_initial_disconnected(self):

        self.assertEqual(
            self.thymio.status().state,
            "DISCONNECTED",
        )

    def test_02_connect_disarmed(self):

        self.assertEqual(
            self.thymio.connect().state,
            "DISARMED",
        )

    def test_03_thymio_arm(self):

        self.prepare(self.thymio)

        self.assertEqual(
            self.thymio.status().state,
            "READY",
        )

    def test_04_keyestudio_heartbeat_required(self):

        self.keyestudio.connect()

        with self.assertRaises(RuntimeError):

            self.keyestudio.arm()

    def test_05_keyestudio_arm(self):

        self.prepare(self.keyestudio)

        self.assertEqual(
            self.keyestudio.status().state,
            "READY",
        )

    def test_06_thymio_fixed_duration(self):

        self.prepare(self.thymio)

        command = MotorCommand(
            "T2", "0", 100, 100, 100
        )

        with self.assertRaises(ValueError):

            self.thymio.move(command)

    def test_07_thymio_invalid_motor_pair(self):

        self.prepare(self.thymio)

        command = MotorCommand(
            "T2", "0", 50, 50, 500
        )

        with self.assertRaises(ValueError):

            self.thymio.move(command)

    def test_08_thymio_valid_move(self):

        self.prepare(self.thymio)

        result = self.thymio.move(
            self.thymio_command
        )

        self.assertEqual(result.state, "MOVING")

        self.assertFalse(result.stopped)

        self.assertFalse(
            result.physical_motion_authorized
        )

    def test_09_thymio_normal_completion(self):

        self.prepare(self.thymio)

        self.thymio.move(self.thymio_command)

        self.clock.advance(500)

        result = self.thymio.poll()

        self.assertEqual(result.state, "READY")
        self.assertTrue(result.stopped)

    def test_10_thymio_second_impulse(self):

        self.prepare(self.thymio)

        self.thymio.move(self.thymio_command)

        self.clock.advance(500)

        self.thymio.poll()

        command = MotorCommand(
            "T2", "0", -100, 100, 500
        )

        self.assertEqual(
            self.thymio.move(command).state,
            "MOVING",
        )

    def test_11_thymio_emergency_stop(self):

        self.prepare(self.thymio)

        self.thymio.move(self.thymio_command)

        result = self.thymio.stop()

        self.assertEqual(result.state, "FAULT")

        self.assertTrue(result.stopped)

    def test_12_thymio_no_rearm(self):

        self.prepare(self.thymio)

        self.thymio.stop()

        with self.assertRaises(RuntimeError):

            self.thymio.arm()

    def test_13_keyestudio_valid_move(self):

        self.prepare(self.keyestudio)

        result = self.keyestudio.move(
            self.keyestudio_command
        )

        self.assertEqual(result.state, "MOVING")

    def test_14_keyestudio_duration_limit(self):

        self.prepare(self.keyestudio)

        command = MotorCommand(
            "K2", "1", 30, 30, 101
        )

        with self.assertRaises(ValueError):

            self.keyestudio.move(command)

    def test_15_keyestudio_duty_limit(self):

        self.prepare(self.keyestudio)

        command = MotorCommand(
            "K2", "1", 31, 30, 100
        )

        with self.assertRaises(ValueError):

            self.keyestudio.move(command)

    def test_16_keyestudio_normal_completion(self):

        self.prepare(self.keyestudio)

        self.keyestudio.move(
            self.keyestudio_command
        )

        self.clock.advance(100)

        result = self.keyestudio.poll()

        self.assertEqual(result.state, "READY")

        self.assertTrue(result.stopped)

    def test_17_keyestudio_watchdog(self):

        self.prepare(self.keyestudio)

        self.clock.advance(501)

        result = self.keyestudio.poll()

        self.assertEqual(result.state, "FAULT")

        self.assertEqual(
            result.fault_reason,
            "WATCHDOG_TIMEOUT",
        )

    def test_18_disconnect_during_motion(self):

        self.prepare(self.keyestudio)

        self.keyestudio.move(
            self.keyestudio_command
        )

        result = (
            self.keyestudio.simulate_disconnect()
        )

        self.assertEqual(result.state, "FAULT")

        self.assertTrue(result.stopped)

        self.assertFalse(result.connected)

    def test_19_duplicate_command(self):

        self.prepare(self.thymio)

        self.thymio.move(self.thymio_command)

        self.clock.advance(500)

        self.thymio.poll()

        with self.assertRaises(RuntimeError):

            self.thymio.move(self.thymio_command)

    def test_20_concurrent_command(self):

        self.prepare(self.thymio)

        self.thymio.move(self.thymio_command)

        command = MotorCommand(
            "T2", "0", 100, 100, 500
        )

        with self.assertRaises(RuntimeError):

            self.thymio.move(command)

    def test_21_wrong_robot(self):

        self.prepare(self.thymio)

        with self.assertRaises(ValueError):

            self.thymio.move(
                self.keyestudio_command
            )

    def test_22_disarm_after_completion(self):

        self.prepare(self.keyestudio)

        self.keyestudio.move(
            self.keyestudio_command
        )

        self.clock.advance(100)

        self.keyestudio.poll()

        self.assertEqual(
            self.keyestudio.disarm().state,
            "DISARMED",
        )

    def test_23_no_disarm_while_moving(self):

        self.prepare(self.thymio)

        self.thymio.move(self.thymio_command)

        with self.assertRaises(RuntimeError):

            self.thymio.disarm()

    def test_24_physical_operation_disabled(self):

        config = copy.deepcopy(self.config)

        config["physical_motion_enabled"] = True

        with self.assertRaises(ValueError):

            SimulatedExecutor(
                "0", config, self.clock
            )

    def test_25_close_preserves_fault(self):

        self.prepare(self.keyestudio)

        self.keyestudio.stop()

        result = self.keyestudio.close()

        self.assertEqual(result.state, "FAULT")

        self.assertFalse(result.connected)

    def test_26_heartbeat_no_auto_rearm(self):

        self.prepare(self.keyestudio)

        self.clock.advance(501)

        with self.assertRaises(RuntimeError):

            self.keyestudio.heartbeat()

        self.assertEqual(
            self.keyestudio.status().state,
            "FAULT",
        )


if __name__ == "__main__":

    unittest.main(verbosity=2)
