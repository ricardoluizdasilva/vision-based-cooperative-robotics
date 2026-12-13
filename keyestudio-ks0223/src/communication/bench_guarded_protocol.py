"""V411.9.3 - Guarded bench protocol integration.

Experimental simulation integration.
Not authorized for physical operation.
"""

from src.communication.bench_protocol import (
    BenchSimulationProtocol,
)

from src.communication.incremental_protocol import (
    IncrementalSimulatedExecutor,
)

from src.communication.incremental_safety_protocol import (
    GuardedSimulationAdapter,
)


class GuardedBenchProtocol(BenchSimulationProtocol):

    def __init__(self, adapter, clock=None):

        if type(adapter) is not GuardedSimulationAdapter:

            raise TypeError(
                "GUARDED_SIMULATION_ADAPTER_REQUIRED"
            )

        super().__init__(
            IncrementalSimulatedExecutor(),
            clock=clock,
        )

        self.executor = adapter

    def _dispatch(self, command_id, command, payload):

        # STOP remains available after faults.
        if command == "STOP":

            self.authorization.fail(
                "SESSION_TERMINATED"
            )

            self.policy.stop()

            if not self.executor.stop():

                self.fail_session("STOP_UNCONFIRMED")

                return self.error(
                    command_id,
                    "STOP_UNCONFIRMED",
                    "Executor rejected stop",
                )

            return self.ack(
                command_id,
                {"accepted": True},
            )

        return super()._dispatch(
            command_id,
            command,
            payload,
        )
