"""V413.11 - EXP39C2 distributed bench simulation.

Mandatory SimulatedGPIO.
No physical motor initialization.
"""

import logging
import signal
import threading
import time
import select
import sys

from contextlib import ExitStack

from scripts.run_robot_server import SimulatedGPIO
from scripts.run_robot_server_integrated import wait_until_ready

from src.hardware.motors import MotorController

from src.control.safety_executor import (
    SafetyExecutor,
    SafetySupervisorAdapter,
)

from src.control.guarded_executor import WatchdogAdapter
from src.control.power_monitor import PowerMonitor
from src.control.watchdog import Watchdog

from src.communication.server import KRCPServer

from src.communication.incremental_safety_protocol import (
    GuardedSimulationAdapter,
)

from src.communication.navigation_lifecycle_simulation import (
    NavigationLifecycleSimulation,
)

from src.communication.navigation_lifecycle_supervisor import (
    NavigationLifecycleSupervisor,
)

from src.communication.navigation_supervised_protocol import (
    SupervisedNavigationProtocol,
)

from src.communication.physical_bench_policy import (
    BenchState,
)


def require(condition, reason):

    if not condition:
        raise RuntimeError(reason)


class SimulationServer(KRCPServer):

    def __init__(
        self,
        protocol,
        supervisor,
        connected,
        **kwargs,
    ):

        if type(protocol) is not SupervisedNavigationProtocol:
            raise TypeError("SIMULATION_PROTOCOL_REQUIRED")

        super().__init__(
            protocol=protocol,
            **kwargs,
        )

        self.supervisor = supervisor
        self.connected = connected

    def _process_frame(self, frame, history):

        response = super()._process_frame(
            frame, history
        )

        if response["status"] == "ERROR":

            self.protocol.manager.fail(
                "TCP_PROTOCOL_ERROR"
            )

        return response

    def _handle_client(self, conn, addr):

        try:

            self.supervisor.start()

            self.connected.set()

            return super()._handle_client(
                conn, addr
            )

        finally:

            self.protocol.invalidate_session()

            self._stop_event.set()


def main():

    logging.basicConfig(
        level=logging.INFO,
        format=(
            "%(asctime)s | %(threadName)s | "
            "%(levelname)s | %(message)s"
        ),
    )

    shutdown = threading.Event()
    connected = threading.Event()
    completed = threading.Event()

    operator_errors = []
    server_errors = []

    def request_shutdown(signum, frame):
        shutdown.set()

    for sig in (
        signal.SIGINT,
        signal.SIGTERM,
        signal.SIGHUP,
    ):
        signal.signal(sig, request_shutdown)

    gpio = SimulatedGPIO()

    def motor_factory():

        require(
            type(gpio) is SimulatedGPIO,
            "PHYSICAL_GPIO_FORBIDDEN",
        )

        motor = MotorController(gpio=gpio)

        require(
            motor.gpio is gpio,
            "SIMULATED_BACKEND_MISMATCH",
        )

        return motor

    executor = SafetyExecutor(
        motor_factory=motor_factory,
        watchdog_timeout=0.5,
        supervision_timeout=0.05,
    )

    primary = Watchdog(
        WatchdogAdapter(executor),
        interval_s=0.01,
    )

    secondary = Watchdog(
        SafetySupervisorAdapter(executor),
        interval_s=0.01,
    )

    power = PowerMonitor(
        on_fault=executor.power_fault,
        interval_s=0.1,
    )

    adapter = GuardedSimulationAdapter(
        executor
    )

    manager = NavigationLifecycleSimulation(
        adapter
    )

    supervisor = NavigationLifecycleSupervisor(
        manager,
        interval_s=0.01,
        communication_timeout_s=0.5,
    )

    protocol = SupervisedNavigationProtocol(
        manager,
        supervisor,
    )

    server = SimulationServer(
        protocol=protocol,
        supervisor=supervisor,
        connected=connected,
        host="127.0.0.1",
        port=18778,
        allowed_client="127.0.0.1",
        client_timeout=3,
    )

    def serve():

        try:
            server.serve_forever()

        except Exception as error:

            server_errors.append(str(error))
            shutdown.set()

    worker = threading.Thread(
        target=serve,
        name="supervised-krcp",
    )

    def stop_server():

        server.shutdown()

        if worker.ident is not None:

            worker.join(timeout=3)

            require(
                not worker.is_alive(),
                "SERVER_SHUTDOWN_TIMEOUT",
            )

    def check_session():

        require(
            not shutdown.is_set(),
            "SHUTDOWN_REQUESTED",
        )

        with manager.lock:

            require(
                manager.policy.state != BenchState.FAULT,
                manager.policy.fault_reason
                or "SESSION_FAULT",
            )

    def read_confirmation(prompt, timeout=120):

        print(prompt, end="", flush=True)

        deadline = time.monotonic() + timeout

        while time.monotonic() < deadline:

            check_session()

            readable, _, _ = select.select(
                [sys.stdin], [], [], 0.1
            )

            if readable:

                line = sys.stdin.readline()

                require(
                    bool(line),
                    "OPERATOR_INPUT_CLOSED",
                )

                return line.strip()

        raise RuntimeError("OPERATOR_INPUT_TIMEOUT")

    def wait_policy(expected, timeout):

        deadline = time.monotonic() + timeout

        while time.monotonic() < deadline:

            check_session()

            with manager.lock:

                if manager.policy.state == expected:
                    return

            shutdown.wait(0.01)

        raise RuntimeError(
            f"POLICY_TIMEOUT: {expected.value}"
        )

    def local_operator():

        try:

            deadline = time.monotonic() + 120

            while not connected.wait(0.1):

                check_session()

                require(
                    time.monotonic() < deadline,
                    "CLIENT_CONNECTION_TIMEOUT",
                )

            actions = (
                "TURN_RIGHT",
                "TURN_RIGHT",
                "FORWARD",
            )

            for index, action in enumerate(actions, 1):

                cid = f"bench-{index}"

                wait_policy(
                    BenchState.DISARMED,
                    timeout=3,
                )

                expected = (
                    f"AUTHORIZE {index} {action}"
                )

                confirmation = read_confirmation(
                    f"Type {expected}: "
                )

                accepted, reason = (
                    protocol.authorize_local(
                        cid,
                        action,
                        operator_confirmed=(
                            confirmation == expected
                        ),
                    )
                )

                require(accepted, reason)

                print(
                    "LOCAL AUTHORIZATION ACCEPTED:",
                    cid,
                    flush=True,
                )

                wait_policy(
                    BenchState.VERIFY_PENDING,
                    timeout=3,
                )

                require(
                    adapter.status()["state"]
                    == "DISARMED",
                    "DISARM_UNCONFIRMED",
                )

                print(
                    "SOFTWARE STOP AND DISARM: PASS",
                    flush=True,
                )

                expected = f"VERIFIED {index}"

                observation = read_confirmation(
                    f"Type {expected}: "
                )

                accepted, reason = (
                    protocol.verify_local_stop(
                        cid,
                        operator_stopped=(
                            observation == expected
                        ),
                    )
                )

                require(accepted, reason)

                print(
                    "LOCAL STOP CONFIRMED:",
                    cid,
                    flush=True,
                )

            with manager.lock:

                state = manager.state()

                accepted, reason = manager.policy.complete(
                    healthy=state["healthy"],
                    disarmed=(
                        state["state"] == "DISARMED"
                        and state["stopped"] is True
                        and state["stop_pending"] is False
                    ),
                )

                require(accepted, reason)

            completed.set()

            print(
                "LOCAL CAMPAIGN COMPLETED",
                flush=True,
            )

        except Exception as error:

            operator_errors.append(str(error))

            manager.fail(str(error))

            shutdown.set()

    operator = threading.Thread(
        target=local_operator,
        name="local-operator",
        daemon=True,
    )

    result = "FAIL"

    try:

        with ExitStack() as cleanup:

            cleanup.callback(executor.close)
            executor.start()

            cleanup.callback(primary.stop)
            primary.start()

            cleanup.callback(power.stop)
            power.start()

            cleanup.callback(secondary.stop)
            secondary.start()

            wait_until_ready(
                executor,
                primary,
                secondary,
                power,
            )

            executor.enable_safety(
                power,
                secondary,
            )

            cleanup.callback(stop_server)
            cleanup.callback(supervisor.stop)
            cleanup.callback(manager.disconnect)

            initial = adapter.status()

            require(
                initial["healthy"]
                and initial["state"] == "DISARMED",
                "INVALID_INITIAL_STATE",
            )

            print("=" * 65)
            print("EXP51 - SUPERVISED NAVIGATION SIMULATION")
            print("GPIO BACKEND: SimulatedGPIO")
            print("PHYSICAL MOTION: DISABLED")
            print("MAXIMUM PULSES: 3")
            print("LOCAL ARM/DISARM PER PULSE")
            print("=" * 65)

            worker.start()

            require(
                server.wait_until_listening(2),
                "TCP_STARTUP_FAILED",
            )

            print("SERVER READY:", server.bound_address)

            operator.start()

            finish_deadline = None

            while worker.is_alive():

                if shutdown.is_set():
                    break

                if completed.is_set():

                    if finish_deadline is None:
                        finish_deadline = (
                            time.monotonic() + 3
                        )

                    if time.monotonic() >= finish_deadline:
                        raise RuntimeError(
                            "CLIENT_CLOSE_TIMEOUT"
                        )

                else:

                    check_session()

                    if connected.is_set():

                        state = supervisor.status()

                        # COMPLETED is allowed to stop
                        # the lifecycle supervisor.

                        with manager.lock:

                            finished = (
                                manager.policy.state
                                == BenchState.COMPLETED
                            )

                        require(
                            state["running"] or finished,
                            "SUPERVISOR_UNAVAILABLE",
                        )

                shutdown.wait(0.01)

            require(
                completed.is_set(),
                "INCOMPLETE_LOCAL_CAMPAIGN",
            )

            require(
                not operator_errors,
                str(operator_errors),
            )

            require(
                not server_errors,
                str(server_errors),
            )

            print("LOCAL CONFIRMATIONS: 3/3")

        require(
            gpio.values
            and all(
                value == 0
                for value in gpio.values.values()
            ),
            "SIMULATED_OUTPUT_NOT_LOW",
        )

        result = "PASS"

    except Exception:

        logging.exception("EXP39C2 FAILED")

    finally:

        shutdown.set()

        if operator.ident is not None:
            operator.join(timeout=1)

        print("=" * 65)
        print("RESULT:", result)
        print("OPERATOR ERRORS:", operator_errors)
        print("SERVER ERRORS:", server_errors)
        print("FINAL SIMULATED GPIO:", gpio.values)

        print(
            "ALL SIMULATED OUTPUTS LOW:",
            bool(gpio.values)
            and all(
                value == 0
                for value in gpio.values.values()
            ),
        )

        print("LIFECYCLE SUPERVISOR:", supervisor.status())
        print("PRIMARY WATCHDOG:", primary.status())
        print("SECONDARY SUPERVISOR:", secondary.status())
        print("POWER MONITOR:", power.status())

        print("PHYSICAL COMMANDS SENT: 0")
        print("NAVIGATION AUTHORIZED: FALSE")

    return 0 if result == "PASS" else 1


if __name__ == "__main__":
    raise SystemExit(main())
