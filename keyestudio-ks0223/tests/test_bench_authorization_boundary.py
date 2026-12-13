"""V415.5 - Authorization boundary validation.

Simulation only. No physical GPIO initialization.
"""

import unittest

from unittest.mock import patch

from src.communication.incremental_protocol import (
    IncrementalSimulatedExecutor,
)

from src.communication.bench_lifecycle_simulation import (
    BenchLifecycleSimulation,
)

from src.communication.physical_bench_policy import (
    BenchState,
)


class AuthorizationBoundaryTests(unittest.TestCase):

    def setUp(self):

        self.now = 1.0

        self.executor = IncrementalSimulatedExecutor(
            clock=lambda: self.now
        )

        self.manager = BenchLifecycleSimulation(
            self.executor,
            clock=lambda: self.now,
        )

    def authorize(self):

        return self.manager.authorize_local(
            "bench-1",
            "FORWARD",
            operator_confirmed=True,
        )

    def execute(self):

        return self.manager.execute_authorized(
            "bench-1",
            "FORWARD",
        )

    def test_01_expiration_during_arm(self):

        self.assertTrue(self.authorize()[0])

        original_arm = self.executor.arm

        def delayed_arm():

            accepted = original_arm()

            self.now += 2.001

            return accepted

        with patch.object(
            self.executor,
            "arm",
            side_effect=delayed_arm,
        ), patch.object(
            self.executor,
            "move",
            wraps=self.executor.move,
        ) as move:

            self.assertFalse(self.execute()[0])

            move.assert_not_called()

        self.assertEqual(
            self.manager.policy.state,
            BenchState.FAULT,
        )

        self.assertEqual(
            len(self.executor.moves),
            0,
        )

    def test_02_expiration_at_boundary(self):

        self.assertTrue(self.authorize()[0])

        self.now += 2.0

        self.assertFalse(self.execute()[0])

        self.assertEqual(
            len(self.executor.moves),
            0,
        )

    def test_03_communication_lost_after_arm(self):

        self.assertTrue(self.authorize()[0])

        self.manager.communication_guard = (
            lambda: False
        )

        with patch.object(
            self.executor,
            "move",
            wraps=self.executor.move,
        ) as move:

            self.assertFalse(self.execute()[0])

            move.assert_not_called()

        self.assertEqual(
            self.manager.policy.state,
            BenchState.FAULT,
        )

    def test_04_no_retry_after_expiration(self):

        self.assertTrue(self.authorize()[0])

        self.now += 2.001

        self.assertFalse(self.execute()[0])

        self.assertFalse(self.authorize()[0])

        self.assertFalse(self.execute()[0])

        self.assertEqual(
            len(self.executor.moves),
            0,
        )

    def test_05_no_physical_authorization(self):

        state = self.manager.status()

        self.assertIs(
            state["simulated"], True
        )

        self.assertIs(
            state["physical_motion_enabled"], False
        )

        self.assertIs(
            state["navigation_authorized"], False
        )


if __name__ == "__main__":
    unittest.main()
