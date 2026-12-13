"""V413.6 - Guarded bench lifecycle simulation.

Restricted to mock motor tests.
Not authorized for physical operation.
"""

from src.communication.navigation_policy import NavigationPolicy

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


class NavigationLifecycleSimulation(
    BenchLifecycleSimulation
):

    def __init__(self, adapter, clock=None, *, maximum_pulses=100):

        if type(adapter) is not GuardedSimulationAdapter:
            raise TypeError(
                "GUARDED_SIMULATION_ADAPTER_REQUIRED"
            )

        super().__init__(
            IncrementalSimulatedExecutor(),
            clock=clock,
        )

        self.policy = NavigationPolicy(clock=self.clock, maximum_pulses=maximum_pulses)

        self.executor = RestrictedBenchAdapter(
            adapter
        )
