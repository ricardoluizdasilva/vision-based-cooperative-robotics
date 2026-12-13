"""V411.8 - Physical bench application mock tests.

No GPIO or physical motor access.
"""

import io
import json
import tempfile
import unittest

from pathlib import Path
from unittest.mock import Mock, patch

from scripts import run_incremental_physical_bench as trial


class IncrementalBenchTests(unittest.TestCase):

    def run_trial(self, failure=None):

        executor = Mock()

        state = {
            "state": "DISARMED",
            "stop_pending": False,
        }

        def arm():
            state["state"] = "READY"
            return True

        def disarm():
            state["state"] = "DISARMED"
            return True

        executor.arm.side_effect = arm
        executor.disarm.side_effect = disarm

        executor.heartbeat.return_value = True
        executor.move.return_value = True

        supervisor = Mock()

        supervisor.status.return_value = {
            "running": False,
            "last_error": None,
        }

        power = Mock()

        power.status.return_value = {
            "running": False,
            "healthy": True,
            "last_flags": "0x0",
        }

        confirmations = [
            "ENABLE THREE BENCH PULSES",
            "EXECUTE 1 FORWARD",
            "VERIFIED",
            "EXECUTE 2 TURN_LEFT",
            "VERIFIED",
            "EXECUTE 3 TURN_RIGHT",
            "VERIFIED",
        ]

        if failure == "authorization":
            confirmations[0] = "CANCEL"

        elif failure == "operator":
            confirmations[2] = "NOT VERIFIED"

        elif failure == "second_pulse":
            confirmations[3] = "CANCEL"

        elif failure == "move":
            executor.move.return_value = False

        elif failure == "disarm":
            executor.disarm.side_effect = None
            executor.disarm.return_value = False

        elif failure == "cleanup":
            executor.close.side_effect = RuntimeError(
                "MOCK_SHUTDOWN_FAILURE"
            )

        def wait_stopped(*args, **kwargs):

            if failure == "timeout":
                raise RuntimeError(
                    "STOP_CONFIRMATION_TIMEOUT"
                )

            return dict(state)

        with tempfile.TemporaryDirectory() as directory:

            root = Path(directory)
            evidence = root / "evidencias"
            evidence.mkdir()

            with patch.object(
                trial, "ROOT", root
            ), patch.object(
                trial.socket, "gethostname",
                return_value="madrlspi4robot"
            ), patch.object(
                trial, "read_power_status",
                return_value=0
            ), patch.object(
                trial, "SafetyExecutor",
                return_value=executor
            ) as factory, patch.object(
                trial, "MotorController"
            ) as motor, patch.object(
                trial, "Watchdog",
                return_value=supervisor
            ), patch.object(
                trial, "PowerMonitor",
                return_value=power
            ), patch.object(
                trial, "wait_until_ready"
            ), patch.object(
                trial, "validate_health",
                side_effect=lambda *a: dict(state)
            ), patch.object(
                trial, "wait_stopped",
                side_effect=wait_stopped
            ), patch(
                "builtins.input",
                side_effect=confirmations
            ), patch(
                "sys.stdout",
                new_callable=io.StringIO
            ):

                result = trial.main()

            motor.assert_not_called()

            if failure == "authorization":

                self.assertEqual(result, 1)
                factory.assert_not_called()
                executor.move.assert_not_called()

                return

            executor.close.assert_called_once()

            reports = list(evidence.glob("*.json"))

            self.assertEqual(len(reports), 1)

            report = json.loads(
                reports[0].read_text()
            )

            self.assertIs(
                report["navigation_authorized"],
                False,
            )

            if failure is None:

                self.assertEqual(result, 0)
                self.assertEqual(report["result"], "PASS")

                self.assertEqual(
                    executor.move.call_count, 3
                )

                self.assertEqual(
                    executor.arm.call_count, 3
                )

                self.assertEqual(
                    executor.disarm.call_count, 3
                )

                self.assertEqual(
                    len(report["completed_pulses"]), 3
                )

                commands = [
                    call.args
                    for call in executor.move.call_args_list
                ]

                self.assertEqual(
                    commands,
                    [
                        (30, 30, 100),
                        (-30, 30, 100),
                        (30, -30, 100),
                    ],
                )

            else:

                self.assertEqual(result, 1)
                self.assertEqual(report["result"], "FAIL")

                if failure == "cleanup":
                    self.assertEqual(
                        executor.move.call_count, 3
                    )
                else:
                    self.assertEqual(
                        executor.move.call_count, 1
                    )

    def test_01_normal_cycle(self):
        self.run_trial()

    def test_02_initial_authorization_denied(self):
        self.run_trial("authorization")

    def test_03_mechanical_stop_unconfirmed(self):
        self.run_trial("operator")

    def test_04_second_pulse_cancelled(self):
        self.run_trial("second_pulse")

    def test_05_move_rejected(self):
        self.run_trial("move")

    def test_06_stop_timeout(self):
        self.run_trial("timeout")

    def test_07_disarm_rejected(self):
        self.run_trial("disarm")

    def test_08_shutdown_failure(self):
        self.run_trial("cleanup")


if __name__ == "__main__":
    unittest.main()
