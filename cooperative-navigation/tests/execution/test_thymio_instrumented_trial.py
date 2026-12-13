"""V409.9 - Instrumented characterization integration."""

import io
import json
import sys
import tempfile
import unittest

from pathlib import Path
from unittest.mock import Mock, patch

from scripts import caracterizar_thymio_physical_v4099 as trial


class InstrumentedTrialTests(unittest.TestCase):

    def run_trial(self, failure=None):

        adapter = Mock()

        adapter.connect.return_value = {
            "stopped": True,
            "executor_loaded": True,
        }

        adapter.status.return_value = {
            "stopped": True,
        }

        adapter.controller.impulso.return_value = {
            "sequence": 1,
            "ack_received": True,
            "done_received": True,
            "ack_to_done_s": 0.5,
        }

        capture = Mock()

        capture.events = [
            {
                "event_id": 100,
                "args": [1],
                "received_ns": 1_400_000_000,
            },
            {
                "event_id": 101,
                "args": [1],
                "received_ns": 1_900_000_000,
            },
        ]

        capture.bridge.records = [
            {
                "received_ns": 2_500_000_000,
                "variables": {
                    "motor.left.speed": (
                        65534 if failure == "movement" else 0
                    ),
                    "motor.right.speed": 0,
                },
            }
        ]

        capture.find_done.return_value = (
            capture.events[1]
        )

        capture.confirm_stationary.return_value = {
            "reason": "STOP_TELEMETRY_CONFIRMED",
            "observations": [{}, {}],
            "anomalies": [],
        }

        if failure == "movement":

            adapter.controller.impulso.side_effect = (
                RuntimeError("NONZERO_MOTOR_SPEED")
            )

        elif failure == "telemetry":

            capture.confirm_stationary.side_effect = (
                RuntimeError("STOP_CONFIRMATION_TIMEOUT")
            )

        elif failure == "done":

            capture.find_done.side_effect = (
                RuntimeError("DONE_EVENT_MISSING")
            )

        before = {
            "poses": {
                "0": {
                    "x_cm": 25,
                    "y_cm": 35,
                    "heading_deg": 90,
                },
                "1": {
                    "x_cm": 75,
                    "y_cm": 85,
                    "heading_deg": 90,
                },
            }
        }

        after = json.loads(json.dumps(before))

        after["poses"]["0"]["heading_deg"] += 17

        characterizer = Mock()

        characterizer.collect.side_effect = [
            before,
            after,
        ]

        characterizer.read.return_value = {
            "sensor_timestamp_ns": 1_000_000_000,
            "robots": {
                rid: {
                    "x_cm": pose["x_cm"],
                    "y_cm": pose["y_cm"],
                    "robot_heading_deg": pose["heading_deg"],
                }
                for rid, pose in before["poses"].items()
            },
        }

        validator = Mock()

        validator.radii = {
            "0": 10.707788,
            "1": 17.214869,
        }

        with tempfile.TemporaryDirectory() as directory:

            root = Path(directory)

            evidence = (
                root / "evidencias/seguranca/metricas"
            )

            evidence.mkdir(parents=True)

            with patch.object(
                trial, "ROOT", root
            ), patch.object(
                trial, "load", return_value={}
            ), patch.object(
                trial, "SafetyValidator",
                return_value=validator
            ), patch.object(
                trial, "VisualCharacterizer",
                return_value=characterizer
            ), patch.object(
                trial, "ThymioPhysicalAdapter",
                return_value=adapter
            ), patch.object(
                trial, "TelemetryCapture",
                return_value=capture
            ), patch.object(
                trial, "boottime_ns",
                return_value=1_300_000_000
            ), patch.object(
                sys, "argv",
                ["test", "--action", "TURN_LEFT"]
            ), patch(
                "builtins.input",
                return_value="ONE THYMIO LEFT"
            ), patch(
                "sys.stdout",
                new_callable=io.StringIO
            ):

                result = trial.main()

            files = list(evidence.glob("*.json"))

            self.assertEqual(len(files), 1)

            report = json.loads(files[0].read_text())

            adapter.close.assert_called_once()
            capture.close.assert_called_once()

            adapter.controller.impulso.assert_called_once()

            self.assertEqual(
                report["telemetry_records"],
                capture.bridge.records,
            )

            self.assertEqual(
                report["aseba_events"],
                capture.events,
            )

            self.assertIs(
                report["navigation_authorized"],
                False,
            )

            if failure is None:

                self.assertEqual(result, 0)

                self.assertEqual(
                    report["result"],
                    "MEASUREMENT_COMPLETED",
                )

                capture.confirm_stationary.assert_called_once()

                self.assertEqual(
                    characterizer.collect.call_count,
                    2,
                )

            else:

                self.assertEqual(result, 1)

                self.assertEqual(
                    report["result"],
                    "FAIL",
                )

                self.assertEqual(
                    characterizer.collect.call_count,
                    1,
                )

                if failure in ("movement", "done"):

                    capture.confirm_stationary.assert_not_called()

    def test_01_normal_cycle(self):
        self.run_trial()

    def test_02_original_stop_failure(self):
        self.run_trial("movement")

    def test_03_telemetry_timeout(self):
        self.run_trial("telemetry")

    def test_04_missing_done(self):
        self.run_trial("done")


if __name__ == "__main__":
    unittest.main()
