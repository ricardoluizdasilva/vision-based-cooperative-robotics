"""V413.8 - Independent lifecycle simulation supervisor.

Simulation tests only.
No physical GPIO initialization.
"""

import threading
import time

from src.communication.navigation_lifecycle_simulation import (
    NavigationLifecycleSimulation,
)

from src.communication.physical_bench_policy import (
    BenchState,
)


class NavigationLifecycleSupervisor:

    def __init__(
        self,
        manager,
        interval_s=0.01,
        communication_timeout_s=0.5,
    ):

        if type(manager) is not NavigationLifecycleSimulation:
            raise TypeError("SIMULATION_MANAGER_REQUIRED")

        if not 0 < interval_s <= 0.02:
            raise ValueError("INVALID_SUPERVISION_INTERVAL")

        if not 0 < communication_timeout_s <= 0.5:
            raise ValueError("INVALID_COMMUNICATION_TIMEOUT")

        self.manager = manager

        self.interval_s = interval_s

        self.communication_timeout_s = (
            communication_timeout_s
        )

        self.lock = threading.RLock()

        self.stop_event = threading.Event()

        self.thread = None

        self.last_heartbeat = None

        self.cycles = 0
        self.overruns = 0
        self.max_cycle_ms = 0.0

        self.fault_reason = None

    def heartbeat(self):

        failure = None

        with self.lock:

            if (
                self.stop_event.is_set()
                or self.fault_reason is not None
            ):
                return False

            now = time.monotonic()

            if (
                self.last_heartbeat is not None
                and now - self.last_heartbeat
                >= self.communication_timeout_s
            ):

                self.fault_reason = (
                    "COMMUNICATION_TIMEOUT"
                )

                self.stop_event.set()

                failure = self.fault_reason

            else:

                self.last_heartbeat = now

                return True

        # Never acquire the manager lock while
        # holding the supervisor lock.

        self.manager.fail(failure)

        return False

    def communication_valid(self):

        with self.lock:

            if (
                self.stop_event.is_set()
                or self.fault_reason is not None
                or self.thread is None
                or not self.thread.is_alive()
                or self.last_heartbeat is None
            ):
                return False

            age = (
                time.monotonic()
                - self.last_heartbeat
            )

            return (
                0 <= age
                < self.communication_timeout_s
            )

    def start(self):

        with self.lock:

            if (
                self.thread is not None
                or self.stop_event.is_set()
            ):
                raise RuntimeError(
                    "SUPERVISOR_RESTART_FORBIDDEN"
                )

            self.last_heartbeat = time.monotonic()

            self.thread = threading.Thread(
                target=self.run,
                name="navigation-lifecycle-supervisor",
                daemon=True,
            )

            self.thread.start()

    def run(self):

        try:

            while not self.stop_event.is_set():

                started = time.monotonic()

                with self.lock:

                    if (
                        started - self.last_heartbeat
                        >= self.communication_timeout_s
                    ):

                        raise RuntimeError(
                            "COMMUNICATION_TIMEOUT"
                        )

                with self.manager.lock:

                    if (
                        self.manager.policy.state
                        == BenchState.COMPLETED
                    ):

                        return

                    accepted, reason = (
                        self.manager.tick()
                    )

                    if not accepted:
                        raise RuntimeError(reason)

                elapsed = (
                    time.monotonic() - started
                )

                with self.lock:

                    self.cycles += 1

                    self.max_cycle_ms = max(
                        self.max_cycle_ms,
                        elapsed * 1000,
                    )

                    if elapsed > self.interval_s:
                        self.overruns += 1

                self.stop_event.wait(
                    max(
                        0,
                        self.interval_s - elapsed,
                    )
                )

        except Exception as error:

            with self.lock:

                if self.fault_reason is None:
                    self.fault_reason = str(error)

            self.manager.fail(
                self.fault_reason
            )

        finally:

            self.stop_event.set()

    def stop(self):

        self.stop_event.set()

        with self.manager.lock:

            if (
                self.manager.policy.state
                not in {
                    BenchState.COMPLETED,
                    BenchState.FAULT,
                }
            ):

                self.manager.fail(
                    "SUPERVISOR_STOPPED"
                )

        if self.thread is not None:

            self.thread.join(timeout=1)

            if self.thread.is_alive():

                raise RuntimeError(
                    "SUPERVISOR_SHUTDOWN_TIMEOUT"
                )

    def status(self):

        with self.lock:

            return {
                "running": (
                    self.thread is not None
                    and self.thread.is_alive()
                ),
                "interval_ms": (
                    self.interval_s * 1000
                ),
                "communication_timeout_ms": (
                    self.communication_timeout_s
                    * 1000
                ),
                "cycles": self.cycles,
                "overruns": self.overruns,
                "max_cycle_ms": self.max_cycle_ms,
                "fault_reason": self.fault_reason,
                "physical_motion_enabled": False,
                "navigation_authorized": False,
            }
