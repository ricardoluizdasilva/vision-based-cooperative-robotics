"""EXP26B - Integrated supervisor and executor tests."""

import copy
import json
import unittest

from pathlib import Path

from src.execution.coordinator import ExecutionCoordinator
from src.execution.models import MotorCommand
from src.execution.simulated import SimulatedExecutor

from src.safety.models import MotionRequest
from src.safety.validators import SafetyValidator
from src.safety.supervisor import CentralSafetySupervisor


ROOT = Path(__file__).resolve().parents[2]


class FakeClock:

    def __init__(self):
        self.now_ns = 10_000_000_000

    def __call__(self):
        return self.now_ns

    def advance(self, milliseconds):
        self.now_ns += milliseconds * 1_000_000


def load_config(path):

    return json.loads(
        (ROOT / path).read_text()
    )


class CoordinatorTests(unittest.TestCase):

    def setUp(self):

        self.clock = FakeClock()

        self.config = load_config(
            "config/execution/executors_v407.json"
        )

        safety = load_config(
            "config/safety/safety_v407.json"
        )

        planner = load_config(
            "config/planning/planner_v406.json"
        )

        self.supervisor = CentralSafetySupervisor(
            SafetyValidator(safety, planner)
        )

        self.executors = {
            robot_id: SimulatedExecutor(
                robot_id,
                self.config,
                self.clock,
            )
            for robot_id in ("0", "1")
        }

        self.coordinator = ExecutionCoordinator(
            self.supervisor,
            self.executors,
            self.clock,
        )

        self.perception = {
            "session": "EXP26B",
            "frame_id": 1,
            "timestamp_monotonic_ns": self.clock(),
            "localization_valid": True,
            "fixed_references": [10, 11, 13],
            "robots": {
                "0": {
                    "x_cm": 30.0,
                    "y_cm": 40.0,
                    "robot_heading_deg": 0.0,
                    "inside_arena": True,
                },
                "1": {
                    "x_cm": 70.0,
                    "y_cm": 90.0,
                    "robot_heading_deg": 270.0,
                    "inside_arena": True,
                },
            },
        }

        self.obstacles = [
            {
                "name": "Can",
                "center_cm": [91.44, 105.0],
                "radius_cm": 5.6,
            },
            {
                "name": "Cup",
                "center_cm": [25.95, 10.0],
                "radius_cm": 8.75,
            },
        ]

        self.thymio_request = MotionRequest(
            "0", 30.5, 40.0, 500
        )

        self.thymio_command = MotorCommand(
            "T1", "0", 100, 100, 500
        )

        self.keyestudio_request = MotionRequest(
            "1", 70.0, 89.5, 100
        )

        self.keyestudio_command = MotorCommand(
            "K1", "1", 30, 30, 100
        )

    def prepare(self):

        self.assertTrue(
            self.coordinator.initialize()
        )

        self.assertTrue(
            self.coordinator.arm_supervisor(
                self.perception
            )
        )

    def move(self, robot_id):

        if robot_id == "0":

            request = self.thymio_request
            command = self.thymio_command

        else:

            request = self.keyestudio_request
            command = self.keyestudio_command

        return self.coordinator.request_motion(
            request,
            command,
            self.perception,
            self.obstacles,
        )

    def advance(self, milliseconds):

        self.clock.advance(milliseconds)

        self.perception["frame_id"] += 1

        self.perception[
            "timestamp_monotonic_ns"
        ] = self.clock()

        return self.coordinator.tick(
            self.perception
        )

    def assert_all_stopped(self):

        for executor in self.executors.values():

            self.assertTrue(
                executor.status().stopped
            )

            self.assertFalse(
                executor.status()
                .physical_motion_authorized
            )

    def test_01_initialize_and_arm(self):

        self.prepare()

        self.assertEqual(
            self.supervisor.state.value,
            "READY",
        )

    def test_02_thymio_500ms(self):

        self.prepare()
        self.assertTrue(self.move("0"))

        for _ in range(5):

            self.assertTrue(
                self.advance(100)
            )

        self.assertEqual(
            self.supervisor.state.value,
            "READY",
        )

        self.assert_all_stopped()

    def test_03_keyestudio_100ms(self):

        self.prepare()
        self.assertTrue(self.move("1"))

        self.assertTrue(self.advance(100))

        self.assert_all_stopped()

    def test_04_sequential_execution(self):

        self.prepare()

        self.assertTrue(self.move("0"))

        for _ in range(5):

            self.assertTrue(self.advance(100))

        self.assertTrue(self.advance(20))

        self.assertTrue(self.move("1"))

        self.assertTrue(self.advance(100))

        self.assertTrue(
            self.coordinator.complete()
        )

        self.assertEqual(
            self.supervisor.state.value,
            "COMPLETED",
        )

        self.assert_all_stopped()

    def test_05_concurrent_request_blocks_both(self):

        self.prepare()

        self.assertTrue(self.move("0"))

        self.assertFalse(self.move("1"))

        self.assertTrue(
            self.coordinator.fault_latched
        )

        self.assert_all_stopped()

    def test_06_localization_loss(self):

        self.prepare()
        self.assertTrue(self.move("0"))

        self.perception[
            "localization_valid"
        ] = False

        self.assertFalse(
            self.coordinator.tick(self.perception)
        )

        self.assert_all_stopped()

    def test_07_disconnect(self):

        self.prepare()
        self.assertTrue(self.move("1"))

        self.executors["1"].simulate_disconnect()

        self.assertFalse(
            self.coordinator.tick(self.perception)
        )

        self.assert_all_stopped()

    def test_08_watchdog_timeout(self):

        self.prepare()
        self.assertTrue(self.move("1"))

        self.assertFalse(self.advance(501))

        self.assert_all_stopped()

    def test_09_duration_mismatch(self):

        self.prepare()

        request = MotionRequest(
            "0", 30.5, 40.0, 100
        )

        self.assertFalse(
            self.coordinator.request_motion(
                request,
                self.thymio_command,
                self.perception,
                self.obstacles,
            )
        )

        self.assert_all_stopped()

    def test_10_no_rearm_after_fault(self):

        self.prepare()

        self.coordinator.emergency_stop(
            "TEST_FAULT"
        )

        self.assertFalse(
            self.coordinator.initialize()
        )

        self.assertFalse(
            self.coordinator.arm_supervisor(
                self.perception
            )
        )

        self.assert_all_stopped()

    def test_11_invalid_keyestudio_duration(self):

        self.prepare()

        request = MotionRequest(
            "1", 70.0, 89.5, 101
        )

        command = MotorCommand(
            "K2", "1", 30, 30, 101
        )

        self.assertFalse(
            self.coordinator.request_motion(
                request,
                command,
                self.perception,
                self.obstacles,
            )
        )

        self.assert_all_stopped()

    def test_12_unsafe_geometry(self):

        self.prepare()

        invalid = copy.deepcopy(
            self.perception
        )

        invalid["robots"]["0"]["x_cm"] = 2.0

        self.assertFalse(
            self.coordinator.request_motion(
                self.thymio_request,
                self.thymio_command,
                invalid,
                self.obstacles,
            )
        )

        self.assert_all_stopped()


if __name__ == "__main__":

    unittest.main(verbosity=2)
