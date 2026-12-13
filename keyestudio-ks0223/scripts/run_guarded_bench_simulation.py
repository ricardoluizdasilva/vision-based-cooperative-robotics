"""V411.9.6 - Incremental guarded TCP simulation.

Mandatory simulated GPIO.
No physical motor initialization.
"""

import logging
import signal
import threading
import time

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

from src.communication.bench_guarded_protocol import (
    GuardedBenchProtocol,
)


class GuardedSimulationServer(KRCPServer):

    def __init__(self, protocol, **kwargs):

        if type(protocol) is not GuardedBenchProtocol:
            raise TypeError("GUARDED_SIMULATION_REQUIRED")

        super().__init__(protocol=protocol, **kwargs)

    def _process_frame(self, frame, history):

        response = super()._process_frame(
            frame, history
        )

        if response["status"] == "ERROR":

            self.protocol.fail_session(
                response["payload"].get(
                    "code", "PROTOCOL_ERROR"
                )
            )

        return response

    def _handle_client(self, conn, addr):

        try:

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

        if type(gpio) is not SimulatedGPIO:

            raise RuntimeError(
                "PHYSICAL_GPIO_FORBIDDEN"
            )

        motor = MotorController(gpio=gpio)

        if motor.gpio is not gpio:

            raise RuntimeError(
                "SIMULATED_BACKEND_MISMATCH"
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

    protocol = GuardedBenchProtocol(
        GuardedSimulationAdapter(executor)
    )

    server = GuardedSimulationServer(
        protocol=protocol,
        host="127.0.0.1",
        port=18772,
        allowed_client="127.0.0.1",
        client_timeout=3,
    )

    server_errors = []

    def serve():

        try:
            server.serve_forever()

        except Exception as error:

            server_errors.append(str(error))
            shutdown.set()

    worker = threading.Thread(
        target=serve,
        name="incremental-krcp",
    )

    def stop_server():

        server.shutdown()

        if worker.ident is not None:

            worker.join(timeout=3)

            if worker.is_alive():

                raise RuntimeError(
                    "SERVER_SHUTDOWN_TIMEOUT"
                )

    exit_code = 1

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
            cleanup.callback(
                protocol.invalidate_session
            )

            initial = protocol.executor.status()

            if not initial["healthy"]:
                raise RuntimeError("INITIAL_SAFETY_FAILURE")

            if initial["state"] != "DISARMED":
                raise RuntimeError("INVALID_INITIAL_STATE")

            print("=" * 65)
            print("V411.9.6 - GUARDED INCREMENTAL SERVER")
            print("MODE: SIMULATION_ONLY")
            print("GPIO BACKEND: SimulatedGPIO")
            print("POWER MONITOR: REAL")
            print("PRIMARY WATCHDOG: ACTIVE")
            print("SECONDARY SUPERVISOR: ACTIVE")
            print("MAXIMUM PULSES: 3")
            print("NAVIGATION AUTHORIZED: FALSE")
            print("=" * 65)

            worker.start()

            if not server.wait_until_listening(2):
                raise RuntimeError("TCP_STARTUP_FAILED")

            print("SERVER READY:", server.bound_address)

            def local_operator():

                actions = (
                    "FORWARD",
                    "TURN_LEFT",
                    "TURN_RIGHT",
                )

                try:

                    for index, action in enumerate(
                        actions, start=1
                    ):

                        deadline = time.monotonic() + 120

                        while time.monotonic() < deadline:

                            if shutdown.is_set():
                                raise RuntimeError(
                                    "SHUTDOWN_REQUESTED"
                                )

                            with protocol.lock:

                                state = protocol.executor.status()

                                if protocol.policy.terminal:
                                    raise RuntimeError(
                                        "SESSION_TERMINAL"
                                    )

                                ready = (
                                    protocol.policy.armed
                                    and state["state"] == "READY"
                                    and state["healthy"] is True
                                    and state["stopped"] is True
                                    and state["stop_pending"] is False
                                )

                            if ready:
                                break

                            time.sleep(0.05)

                        else:
                            raise RuntimeError(
                                "CLIENT_READY_TIMEOUT"
                            )

                        cid = f"bench-{index}"

                        print(
                            f"LOCAL AUTHORIZATION: "
                            f"{cid} {action}",
                            flush=True,
                        )

                        confirmation = input(
                            f"Type AUTHORIZE {index} {action}: "
                        )

                        accepted, reason = (
                            protocol.authorize_local(
                                cid,
                                action,
                                operator_confirmed=(
                                    confirmation
                                    == f"AUTHORIZE {index} {action}"
                                ),
                            )
                        )

                        if not accepted:
                            raise RuntimeError(reason)

                        print(
                            "LOCAL AUTHORIZATION ACCEPTED:",
                            cid,
                            flush=True,
                        )

                        deadline = time.monotonic() + 3

                        while time.monotonic() < deadline:

                            with protocol.lock:

                                state = protocol.policy.status()
                                terminal = state["terminal"]

                                completed = (
                                    cid in
                                    protocol.policy.completed_commands
                                )

                            if terminal:
                                raise RuntimeError(
                                    "SESSION_TERMINAL"
                                )

                            if completed:
                                break

                            if shutdown.is_set():
                                raise RuntimeError(
                                    "SHUTDOWN_REQUESTED"
                                )

                            time.sleep(0.01)

                        else:
                            raise RuntimeError(
                                "PULSE_CONFIRMATION_TIMEOUT"
                            )

                        observation = input(
                            f"Confirm simulated stop "
                            f"{index}; type VERIFIED {index}: "
                        )

                        accepted, reason = (
                            protocol.confirm_local_stop(
                                cid,
                                operator_stopped=(
                                    observation
                                    == f"VERIFIED {index}"
                                ),
                            )
                        )

                        if not accepted:
                            raise RuntimeError(reason)

                        print(
                            "LOCAL STOP CONFIRMED:",
                            cid,
                            flush=True,
                        )

                    print(
                        "LOCAL CAMPAIGN COMPLETED",
                        flush=True,
                    )

                except BaseException as error:

                    print(
                        "LOCAL OPERATOR ERROR:",
                        error,
                        flush=True,
                    )

                    protocol.invalidate_session()
                    shutdown.set()

            operator_thread = threading.Thread(
                target=local_operator,
                name="local-operator",
                daemon=True,
            )

            operator_thread.start()

            while (
                not shutdown.is_set()
                and worker.is_alive()
            ):

                state = executor.status()

                if (
                    state["hardware_fault"]
                    or state["watchdog_failed"]
                    or state["permanent_fault"] is not None
                ):

                    raise RuntimeError(
                        f"EXECUTOR_SAFETY_FAULT: {state}"
                    )

                shutdown.wait(0.01)

            print("SESSION FINISHED")
            print("FINAL POLICY:", protocol.policy.status())

        if server_errors:
            raise RuntimeError(str(server_errors))

        if not gpio.values:
            raise RuntimeError("GPIO_SIMULATION_NOT_INITIALIZED")

        if any(value != 0 for value in gpio.values.values()):
            raise RuntimeError("SIMULATED_OUTPUT_NOT_LOW")

        print("FINAL SIMULATED GPIO:", gpio.values)
        print("ALL SIMULATED OUTPUTS LOW: PASS")
        print("PHYSICAL COMMANDS SENT: 0")
        print("SHUTDOWN: PASS")

        exit_code = 0

    except Exception:

        logging.exception("V411.9.6 execution failed")

    finally:

        print("PRIMARY WATCHDOG:", primary.status())
        print("SECONDARY SUPERVISOR:", secondary.status())
        print("POWER MONITOR:", power.status())

    return exit_code


if __name__ == "__main__":
    raise SystemExit(main())
