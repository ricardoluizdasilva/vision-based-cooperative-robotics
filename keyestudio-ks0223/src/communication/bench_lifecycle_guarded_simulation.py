"""V413.6 - Guarded bench lifecycle simulation.

Restricted to mock motor tests.
Not authorized for physical operation.
"""

from src.communication.bench_lifecycle_simulation import (
    BenchLifecycleSimulation,
)

from src.communication.incremental_protocol import (
    IncrementalSimulatedExecutor,
)

from src.communication.incremental_safety_protocol import (
    GuardedSimulationAdapter,
)


from src.communication.restricted_bench_adapter import (
    RestrictedBenchAdapter,
)


class GuardedBenchLifecycleSimulation(
    BenchLifecycleSimulation
):

    def __init__(self, adapter, clock=None):

        if type(adapter) is not GuardedSimulationAdapter:
            raise TypeError(
                "GUARDED_SIMULATION_ADAPTER_REQUIRED"
            )

        super().__init__(
            IncrementalSimulatedExecutor(),
            clock=clock,
        )

        self.executor = RestrictedBenchAdapter(
            adapter
        )
