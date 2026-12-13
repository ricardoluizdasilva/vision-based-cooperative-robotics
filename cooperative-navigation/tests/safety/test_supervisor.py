"""EXP24 - simulation-only safety supervisor tests."""

import copy
import json
import unittest

from pathlib import Path

from src.safety.models import MotionRequest
from src.safety.states import SafetyState
from src.safety.validators import SafetyValidator
from src.safety.supervisor import (
    CentralSafetySupervisor,
)


ROOT = Path(__file__).resolve().parents[2]

NOW = 10_000_000_000


def load_config(path):

    return json.loads(
        (ROOT / path).read_text()
    )


class SafetySupervisorTests(unittest.TestCase):

    def setUp(self):

        self.safety_config = load_config(
            "config/safety/safety_v407.json"
        )

        self.planner_config = load_config(
            "config/planning/planner_v406.json"
        )

        self.validator = SafetyValidator(
            self.safety_config,
            self.planner_config,
        )

        self.supervisor = CentralSafetySupervisor(
            self.validator
        )

        self.perception = {
            "session": "EXP24_SIMULATION",
            "frame_id": 10,
            "timestamp_monotonic_ns": NOW,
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
                "name": "Coca-Cola can",
                "center_cm": [91.44, 105.0],
                "radius_cm": 5.6,
            },
            {
                "name": "Cup",
                "center_cm": [25.95, 10.0],
                "radius_cm": 8.75,
            },
        ]

        self.request = MotionRequest(
            robot_id="0",
            goal_x_cm=30.5,
            goal_y_cm=40.0,
            duration_ms=100,
        )

    def arm(self):

        return self.supervisor.arm(
            self.perception,
            communication_ok=True,
            both_stopped=True,
            now_ns=NOW,
        )

    def move(self, request=None, perception=None):

        return self.supervisor.request_motion(
            request or self.request,
            perception or self.perception,
            self.obstacles,
            communication_ok=True,
            both_stopped=True,
            now_ns=NOW,
        )

    def assert_fault(self, decision, reason):

        self.assertEqual(
            decision.state, "FAULT"
        )

        self.assertEqual(
            decision.reason, reason
        )

        self.assertFalse(
            decision.simulated_motion_authorized
        )

        self.assertFalse(
            decision.navigation_authorized
        )

        self.assertTrue(
            decision.stop_required
        )

    def test_01_initial_disarmed(self):

        self.assertEqual(
            self.supervisor.state,
            SafetyState.DISARMED,
        )

    def test_02_valid_arm(self):

        decision = self.arm()

        self.assertEqual(decision.state, "READY")
        self.assertFalse(decision.navigation_authorized)

    def test_03_disarmed_motion_rejected(self):

        decision = self.move()

        self.assertFalse(
            decision.simulated_motion_authorized
        )

    def test_04_invalid_localization(self):

        self.perception["localization_valid"] = False

        self.assert_fault(
            self.arm(), "LOCALIZATION_INVALID"
        )

    def test_05_stale_perception(self):

        self.perception[
            "timestamp_monotonic_ns"
        ] = NOW - 501_000_000

        self.assert_fault(
            self.arm(), "STALE_PERCEPTION"
        )

    def test_06_future_timestamp(self):

        self.perception[
            "timestamp_monotonic_ns"
        ] = NOW + 1

        self.assert_fault(
            self.arm(), "FUTURE_TIMESTAMP"
        )

    def test_07_missing_reference(self):

        self.perception["fixed_references"] = [10, 11]

        self.assert_fault(
            self.arm(), "INSUFFICIENT_REFERENCES"
        )

    def test_08_missing_robot(self):

        del self.perception["robots"]["1"]

        self.assert_fault(
            self.arm(), "ROBOT_MISSING"
        )

    def test_09_invalid_coordinates(self):

        self.perception["robots"]["0"]["x_cm"] = (
            float("nan")
        )

        self.assert_fault(
            self.arm(), "INVALID_POSITION"
        )

    def test_10_invalid_heading(self):

        self.perception["robots"]["0"][
            "robot_heading_deg"
        ] = None

        self.assert_fault(
            self.arm(), "INVALID_HEADING"
        )

    def test_11_unsafe_boundary(self):

        self.perception["robots"]["0"]["x_cm"] = 2.0

        self.assert_fault(
            self.arm(), "UNSAFE_ARENA_BOUNDARY"
        )

    def test_12_robot_collision(self):

        self.perception["robots"]["1"][
            "x_cm"
        ] = 35.0

        self.perception["robots"]["1"][
            "y_cm"
        ] = 40.0

        self.assert_fault(
            self.arm(), "ROBOT_COLLISION_RISK"
        )

    def test_13_valid_motion(self):

        self.arm()

        decision = self.move()

        self.assertEqual(
            decision.state, "EXECUTING_THYMIO"
        )

        self.assertTrue(
            decision.simulated_motion_authorized
        )

        self.assertFalse(
            decision.navigation_authorized
        )

    def test_14_excessive_duration(self):

        self.arm()

        request = MotionRequest(
            "0", 30.5, 40.0, 501
        )

        self.assert_fault(
            self.move(request),
            "UNSAFE_DURATION",
        )

    def test_15_excessive_step(self):

        self.arm()

        request = MotionRequest(
            "0", 32.0, 40.0, 100
        )

        self.assert_fault(
            self.move(request),
            "STEP_TOO_LONG",
        )

    def test_16_unsafe_obstacle_goal(self):

        self.arm()

        self.obstacles.append({
            "name": "nearby_obstacle",
            "center_cm": [41.95, 40.0],
            "radius_cm": 1.0,
        })

        request = MotionRequest(
            "0", 31.0, 40.0, 100
        )

        self.assert_fault(
            self.move(request),
            "UNSAFE_GOAL",
        )

    def test_17_concurrent_motion(self):

        self.arm()
        self.move()

        request = MotionRequest(
            "1", 70.0, 89.5, 100
        )

        self.assert_fault(
            self.move(request),
            "CONCURRENT_MOTION_REQUEST",
        )

    def test_18_communication_loss(self):

        self.arm()
        self.move()

        decision = self.supervisor.tick(
            self.perception,
            communication_ok=False,
            now_ns=NOW + 20_000_000,
        )

        self.assert_fault(
            decision, "COMMUNICATION_LOST"
        )

    def test_19_localization_loss(self):

        self.arm()
        self.move()

        invalid = copy.deepcopy(self.perception)

        invalid["localization_valid"] = False

        decision = self.supervisor.tick(
            invalid,
            communication_ok=True,
            now_ns=NOW + 20_000_000,
        )

        self.assert_fault(
            decision, "LOCALIZATION_INVALID"
        )

    def test_20_timed_motion_stop(self):

        self.arm()
        self.move()

        decision = self.supervisor.tick(
            self.perception,
            communication_ok=True,
            now_ns=NOW + 100_000_000,
        )

        self.assertEqual(
            decision.state, "STOPPING"
        )

        self.assertTrue(
            decision.stop_required
        )

    def test_21_stop_confirmation(self):

        self.arm()
        self.move()

        self.supervisor.tick(
            self.perception,
            communication_ok=True,
            now_ns=NOW + 100_000_000,
        )

        decision = self.supervisor.confirm_stop(
            both_stopped=True,
            now_ns=NOW + 110_000_000,
        )

        self.assertEqual(decision.state, "READY")

        self.assertIsNone(
            self.supervisor.active_robot
        )

    def test_22_stop_timeout(self):

        self.arm()
        self.move()

        self.supervisor.tick(
            self.perception,
            communication_ok=True,
            now_ns=NOW + 100_000_000,
        )

        self.assert_fault(
            self.supervisor.confirm_stop(
                both_stopped=True,
                now_ns=NOW + 601_000_000,
            ),
            "STOP_CONFIRMATION_TIMEOUT",
        )

    def test_23_repeated_frame_rejected(self):

        self.arm()
        self.move()

        self.supervisor.tick(
            self.perception,
            communication_ok=True,
            now_ns=NOW + 100_000_000,
        )

        self.supervisor.confirm_stop(
            both_stopped=True,
            now_ns=NOW + 110_000_000,
        )

        self.assert_fault(
            self.move(),
            "FRAME_NOT_NEW",
        )

    def test_24_session_changed(self):

        self.arm()

        changed = copy.deepcopy(self.perception)

        changed["session"] = "NEW_SESSION"

        self.assert_fault(
            self.move(perception=changed),
            "PERCEPTION_SESSION_CHANGED",
        )

    def test_25_no_automatic_rearm(self):

        self.supervisor.fault("TEST_FAULT")

        decision = self.arm()

        self.assertEqual(decision.state, "FAULT")

        self.assertFalse(
            decision.navigation_authorized
        )

    def test_26_manual_reset(self):

        self.supervisor.fault("TEST_FAULT")

        decision = self.supervisor.reset(
            explicit_operator_reset=True,
            both_stopped=True,
        )

        self.assertEqual(
            decision.state, "DISARMED"
        )

    def test_27_reset_without_stop_rejected(self):

        self.supervisor.fault("TEST_FAULT")

        decision = self.supervisor.reset(
            explicit_operator_reset=True,
            both_stopped=False,
        )

        self.assertEqual(decision.state, "FAULT")

    def test_28_mission_completion(self):

        self.arm()

        decision = self.supervisor.complete(
            both_stopped=True
        )

        self.assertEqual(
            decision.state, "COMPLETED"
        )

        self.assertFalse(
            decision.navigation_authorized
        )

    def test_29_second_robot_after_stop(self):

        self.arm()
        self.move()

        self.supervisor.tick(
            self.perception,
            communication_ok=True,
            now_ns=NOW + 100_000_000,
        )

        self.supervisor.confirm_stop(
            both_stopped=True,
            now_ns=NOW + 110_000_000,
        )

        new_state = copy.deepcopy(self.perception)

        new_state["frame_id"] = 11

        new_state[
            "timestamp_monotonic_ns"
        ] = NOW + 120_000_000

        request = MotionRequest(
            "1", 70.0, 89.5, 100
        )

        decision = self.supervisor.request_motion(
            request,
            new_state,
            self.obstacles,
            communication_ok=True,
            both_stopped=True,
            now_ns=NOW + 120_000_000,
        )

        self.assertEqual(
            decision.state,
            "EXECUTING_KEYESTUDIO",
        )

        self.assertTrue(
            decision.simulated_motion_authorized
        )

        self.assertFalse(
            decision.navigation_authorized
        )

    def test_30_physical_mode_rejected(self):

        config = copy.deepcopy(self.safety_config)

        config["physical_motion_enabled"] = True

        with self.assertRaises(ValueError):

            SafetyValidator(
                config,
                self.planner_config,
            )


    def test_31_keyestudio_unsafe_start(self):

        self.arm()

        self.obstacles[0]["center_cm"] = [
            91.44, 91.75
        ]

        request = MotionRequest(
            "1", 70.0, 89.5, 100
        )

        self.assert_fault(
            self.move(request),
            "UNSAFE_START",
        )


if __name__ == "__main__":

    unittest.main(verbosity=2)
