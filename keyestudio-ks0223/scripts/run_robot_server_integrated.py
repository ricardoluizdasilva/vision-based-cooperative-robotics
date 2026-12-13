"""V404.11.6 - Integrated robot application.

SIMULATION ONLY.

Real network communication and power monitoring.
Simulated motor GPIO.
"""

import logging
import signal
import threading
import time
from contextlib import ExitStack

from scripts.run_robot_server import (
    SimulatedGPIO,
    load_config,
)
from src.communication.protocol import KRCPProtocol
from src.communication.server import KRCPServer
from src.control.guarded_executor import WatchdogAdapter
from src.control.power_monitor import PowerMonitor
from src.control.safety_executor import (
    SafetyExecutor,
    SafetySupervisorAdapter,
)
from src.control.watchdog import Watchdog
from src.hardware.motors import MotorController

logger = logging.getLogger("IntegratedRobotServer")


def wait_until_ready(executor, primary, secondary, power):
    """Wait for all mandatory protections."""

    deadline = time.monotonic() + 2

    while time.monotonic() < deadline:
        state = executor.status()

        if state["watchdog_failed"]:
            raise RuntimeError("Primary watchdog failure")

        if state["permanent_fault"] is not None:
            raise RuntimeError(state["permanent_fault"])

        if state["hardware_fault"]:
            raise RuntimeError("Motor controller failure")

        primary_status = primary.status()
        secondary_status = secondary.status()
        power_status = power.status()

        if (
            state["supervision_valid"]
            and primary_status["running"]
            and primary_status["cycles"] > 0
            and secondary_status["running"]
            and secondary_status["cycles"] > 0
            and power_status["running"]
            and power_status["healthy"]
        ):
            return

        time.sleep(0.005)

    raise RuntimeError("Mandatory protections startup timeout")


def main(
    *,
    physical=False,
    arena_action=None,
    arena_operator_confirmed=False,
):

    if arena_action is not None and physical:

        import socket

        if socket.gethostname() != "madrlspi4robot":
            raise RuntimeError("INVALID_PHYSICAL_HOST")

        if arena_operator_confirmed is not True:
            raise RuntimeError(
                "LOCAL_ARENA_AUTHORIZATION_REQUIRED"
            )

        if arena_action not in (
            "FORWARD",
            "TURN_LEFT",
            "TURN_RIGHT",
        ):
            raise RuntimeError(
                "PHYSICAL_ACTION_NOT_VALIDATED"
            )

    logging.basicConfig(
        level=logging.INFO,
        format=("%(asctime)s | %(levelname)s | %(threadName)s | %(message)s"),
    )

    config = load_config()

    executor_config = config["executor"]
    watchdog_config = config["watchdog"]
    network_config = dict(config["communication"])

    if physical or arena_action is not None:
        network_config["host"] = "127.0.0.1"
        network_config["allowed_client"] = "127.0.0.1"

    if arena_action is not None:

        network_config["port"] = (
            18767 if physical else 18766
        )

    shutdown_requested = threading.Event()

    def request_shutdown(signum, frame):
        shutdown_requested.set()

    signal.signal(signal.SIGINT, request_shutdown)
    signal.signal(signal.SIGTERM, request_shutdown)
    signal.signal(signal.SIGHUP, request_shutdown)

    logger.info("=" * 60)
    logger.info("V404.11.6 - INTEGRATED ROBOT SERVER")
    logger.info(
        "Operating mode: %s",
        (
            "PHYSICAL CHARACTERIZATION"
            if physical and arena_action is not None
            else "PHYSICAL BENCH"
            if physical
            else "SIMULATION ONLY"
        ),
    )
    logger.info(
        "Physical GPIO: %s",
        "ENABLED" if physical else "DISABLED",
    )
    logger.info("Power monitoring: REAL")
    logger.info("=" * 60)

    def motor_factory():
        if physical:
            return MotorController()

        return MotorController(gpio=SimulatedGPIO())

    executor = SafetyExecutor(
        motor_factory=motor_factory,
        watchdog_timeout=(watchdog_config["timeout_ms"] / 1000),
        supervision_timeout=0.05,
    )

    primary = Watchdog(
        WatchdogAdapter(executor),
        interval_s=(executor_config["supervision_interval_ms"] / 1000),
    )

    power = PowerMonitor(
        on_fault=executor.power_fault,
        interval_s=0.1,
    )

    secondary = Watchdog(
        SafetySupervisorAdapter(executor),
        interval_s=0.01,
    )

    if arena_action is None:

        protocol = KRCPProtocol(executor)
        server_class = KRCPServer

    else:

        from src.communication.arena_protocol import ArenaProtocol
        from src.communication.arena_server import ArenaServer

        protocol = ArenaProtocol(
            executor,
            action=arena_action,
            physical=physical,
        )

        server_class = ArenaServer

        logger.info(
            "Arena characterization: %s",
            arena_action,
        )

    if physical:
        protocol.MAX_DURATION_MS = 100

    server = server_class(
        protocol=protocol,
        host=network_config["host"],
        port=network_config["port"],
        allowed_client=network_config["allowed_client"],
        client_timeout=network_config["client_timeout_s"],
    )

    server_errors = []

    def serve():
        try:
            server.serve_forever()

        except Exception as exc:
            server_errors.append(exc)
            logger.exception("TCP server failure")

    server_thread = threading.Thread(
        target=serve,
        name="krcp-server",
        daemon=False,
    )

    def stop_server():

        server.shutdown()

        if server_thread.ident is not None:
            server_thread.join(timeout=3)

            if server_thread.is_alive():
                raise RuntimeError("TCP server shutdown timeout")

    def revoke_authorization():
        logger.info("Revoking movement authorization")
        executor.supervisor_fault()

    exit_status = 1

    try:
        with ExitStack() as cleanup:
            cleanup.callback(executor.close)
            executor.start()

            logger.info("SafetyExecutor initialized")

            cleanup.callback(primary.stop)
            primary.start()

            logger.info("Primary watchdog initialized")

            cleanup.callback(power.stop)
            power.start()

            logger.info("PowerMonitor initialized")

            cleanup.callback(secondary.stop)
            secondary.start()

            logger.info("Secondary supervisor initialized")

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
            cleanup.callback(revoke_authorization)

            initial = executor.status()

            if initial["state"] != "DISARMED":
                raise RuntimeError("Unexpected initial robot state")

            if not initial["executor_ready"]:
                raise RuntimeError("Integrated safety unavailable")

            logger.info("All safety protections enabled")

            logger.info(
                "Initial state: %s",
                initial["state"],
            )

            logger.info(
                "Power status: %s",
                initial["power_monitor"],
            )

            if not shutdown_requested.is_set():
                server_thread.start()

                if not server.wait_until_listening(2):
                    raise RuntimeError("TCP server startup failed")

                logger.info(
                    "Server ready: %s",
                    server.bound_address,
                )

                logger.info(
                    "Authorized client: %s",
                    network_config["allowed_client"],
                )

            next_diagnostic = time.monotonic()

            while not shutdown_requested.is_set():
                state = executor.status()

                if state["hardware_fault"]:
                    raise RuntimeError("Motor controller failure")

                if state["watchdog_failed"]:
                    raise RuntimeError(state["watchdog_error"])

                if state["permanent_fault"] is not None:
                    raise RuntimeError(state["permanent_fault"])

                if not state["executor_ready"]:
                    raise RuntimeError("Executor safety unavailable")

                if not primary.status()["running"]:
                    raise RuntimeError("Primary watchdog unavailable")

                if not secondary.status()["running"]:
                    raise RuntimeError("Secondary supervisor unavailable")

                if not power.status()["running"]:
                    raise RuntimeError("PowerMonitor unavailable")

                if not server_thread.is_alive():
                    raise RuntimeError("TCP server stopped unexpectedly")

                now = time.monotonic()

                if now >= next_diagnostic:
                    logger.info(
                        "HEALTH | state=%s | "
                        "power=%s | "
                        "power_age=%.3f ms | "
                        "supervision_age=%.3f ms",
                        state["state"],
                        state["power_monitor"]["last_flags"],
                        state["power_monitor"]["sample_age_ms"],
                        state["supervision_age_ms"],
                    )

                    next_diagnostic = now + 5

                shutdown_requested.wait(0.01)

            logger.info("Starting controlled shutdown")

        if server_errors:
            raise RuntimeError(str(server_errors[0]))

        exit_status = 0

    except Exception:
        logger.exception("Integrated application failure")

    finally:
        logger.info(
            "Final primary watchdog: %s",
            primary.status(),
        )

        logger.info(
            "Final secondary supervisor: %s",
            secondary.status(),
        )

        logger.info(
            "Final PowerMonitor: %s",
            power.status(),
        )

        logger.info(
            "Application exit status: %s",
            exit_status,
        )

    return exit_status


if __name__ == "__main__":
    raise SystemExit(main())
