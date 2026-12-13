"""TCP safety validation without active lifecycle supervision.

Mock motor backend exclusively.
"""

import unittest

import test_bench_supervised_tcp as fixture


class TCPSupervisorAbsenceTestsFixture(fixture.SupervisedTCPTestsFixture):
    START_SUPERVISOR = False


class TCPSupervisorAbsenceTests(TCPSupervisorAbsenceTestsFixture, unittest.TestCase):
    def test_tcp_rejects_movement_without_supervisor(self):

        supervisor_state = self.supervisor.status()

        self.assertFalse(
            supervisor_state["running"]
        )

        self.assertFalse(
            self.supervisor.communication_valid()
        )

        self.assertTrue(
            self.authorize()[0]
        )

        response = self.remote_move()

        self.assertEqual(
            response["status"],
            "ERROR",
            response,
        )

        self.motor.move.assert_not_called()
