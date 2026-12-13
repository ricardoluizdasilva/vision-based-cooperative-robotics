"""V404.9 - Integrated KRCP robot server.

SIMULATION ONLY.

Real TCP transport, executor, watchdog,
state machine and motor controller.

No physical GPIO operations.
"""

import logging
import signal
import time
from pathlib import Path

import yaml

from src.communication.protocol import KRCPProtocol
from src.communication.server import KRCPServer
from src.control.guarded_executor import (
    GuardedExecutor,
    WatchdogAdapter,
)
from src.control.watchdog import Watchdog
from src.hardware.motors import MotorController

PROJECT_ROOT = Path(__file__).resolve().parents[1]
CONFIG_PATH = PROJECT_ROOT / "config" / "executor.yaml"

logger = logging.getLogger("RobotServer")


# ======================================================
# SIMULATED HARDWARE
# ======================================================


class SimulatedPWM:
    """Simulate a PWM channel without physical hardware."""

    def __init__(self, gpio, pin, frequency):
        self.gpio = gpio
        self.pin = pin
        self.frequency = frequency
        self.duty = 0

    def start(self, duty):
        self.ChangeDutyCycle(duty)

    def ChangeDutyCycle(self, duty):
        previous = self.duty

        self.duty = duty
        self.gpio.values[self.pin] = int(duty > 0)

        if previous != duty:
            logger.info(
                "SIM PWM GPIO %s: %s%% -> %s%%",
                self.pin,
                previous,
                duty,
            )

    def stop(self):
        self.ChangeDutyCycle(0)


class SimulatedGPIO:
    """Minimal GPIO interface used by MotorController."""

    BCM = 11
    OUT = 0
    LOW = 0
    HIGH = 1

    def __init__(self):
        self.values = {}

    def setmode(self, mode):
        if mode != self.BCM:
            raise ValueError("BCM mode required")

    def setup(self, pin, mode, initial=0):
        self.values[pin] = initial

    def output(self, pin, value):
        if pin not in self.values:
            raise RuntimeError(f"GPIO {pin} not initialized")

        self.values[pin] = value

    def input(self, pin):
        return self.values[pin]

    def PWM(self, pin, frequency):
        return SimulatedPWM(
            self,
            pin,
            frequency,
        )


# ======================================================
# CONFIGURATION
# ======================================================


def load_config():
    """Load and validate the experimental configuration."""

    with CONFIG_PATH.open(encoding="utf-8") as file:
        config = yaml.safe_load(file)

    if config["version"] != "V404":
        raise ValueError("Invalid configuration version")

    if config["robot"]["id"] != KRCPProtocol.ROBOT_ID:
        raise ValueError("Invalid robot identifier")

    executor = config["executor"]
    watchdog = config["watchdog"]
    communication = config["communication"]

    if executor["initial_state"] != "DISARMED":
        raise ValueError("Initial state must be DISARMED")

    if executor["max_move_duration_ms"] != 200:
        raise ValueError("Unexpected movement duration")

    if executor["max_duty_cycle"] != 30:
        raise ValueError("Unexpected PWM limit")

    if executor["supervision_interval_ms"] != 10:
        raise ValueError("Unexpected supervision interval")

    if watchdog["enabled"] is not True:
        raise ValueError("Watchdog must be enabled")

    if watchdog["auto_rearm"] is not False:
        raise ValueError("Automatic rearm prohibited")

    if watchdog["timeout_ms"] != 500:
        raise ValueError("Unexpected watchdog timeout")

    if watchdog["heartbeat_interval_ms"] != 200:
        raise ValueError("Unexpected heartbeat interval")

    if communication["protocol_version"] != 1:
        raise ValueError("Invalid KRCP version")

    if communication["max_message_size"] != 4096:
        raise ValueError("Unexpected message size limit")

    if communication["host"] != "192.168.1.184":
        raise ValueError("Unexpected server address")

    if communication["allowed_client"] != "192.168.1.129":
        raise ValueError("Unexpected client address")

    if communication["port"] != 8765:
        raise ValueError("Unexpected TCP port")

    if communication["client_timeout_s"] != 10:
        raise ValueError("Unexpected client timeout")

    return config


# ======================================================
# INTEGRATED APPLICATION
# ======================================================


def main():
    logging.basicConfig(
        level=logging.INFO,
        format=("%(asctime)s | %(levelname)s | %(threadName)s | %(message)s"),
    )

    config = load_config()

    executor_config = config["executor"]
    watchdog_config = config["watchdog"]
    network_config = config["communication"]

    logger.info("=" * 60)
    logger.info("V404.9 - KEYESTUDIO ROBOT SERVER")
    logger.info("=" * 60)
    logger.info("Operating mode: SIMULATION ONLY")
    logger.info("Physical GPIO: DISABLED")
    logger.info("Robot ID: keyestudio")

    executor = GuardedExecutor(
        motor_factory=lambda: MotorController(gpio=SimulatedGPIO()),
        watchdog_timeout=(watchdog_config["timeout_ms"] / 1000),
        supervision_timeout=0.05,
    )

    adapter = WatchdogAdapter(executor)

    watchdog = Watchdog(
        executor=adapter,
        interval_s=(executor_config["supervision_interval_ms"] / 1000),
    )

    protocol = KRCPProtocol(executor)

    server = KRCPServer(
        protocol=protocol,
        host=network_config["host"],
        port=network_config["port"],
        allowed_client=network_config["allowed_client"],
        client_timeout=network_config["client_timeout_s"],
    )

    shutdown_requested = False
    exit_status = 0

    def request_shutdown(signum, frame):
        nonlocal shutdown_requested

        shutdown_requested = True

    signal.signal(
        signal.SIGINT,
        request_shutdown,
    )

    signal.signal(
        signal.SIGTERM,
        request_shutdown,
    )

    # The server runs separately so that the main
    # thread can handle termination requests.
    import threading

    server_errors = []

    def serve():
        try:
            server.serve_forever()

        except Exception as exc:
            server_errors.append(exc)
            logger.exception("TCP server failure")

    server_thread = None

    try:
        executor.start()

        logger.info("Executor initialized")

        watchdog.start()

        deadline = time.monotonic() + 2

        while not executor.status()["supervision_valid"]:
            if time.monotonic() >= deadline:
                raise RuntimeError("Watchdog supervision unavailable")

            if not watchdog.status()["running"]:
                raise RuntimeError("Watchdog stopped unexpectedly")

            time.sleep(0.005)

        logger.info("Watchdog initialized and supervision valid")

        logger.info(
            "Initial robot state: %s",
            executor.status()["state"],
        )

        if shutdown_requested:
            return 0

        server_thread = threading.Thread(
            target=serve,
            name="krcp-server",
        )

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

        while not shutdown_requested and server_thread.is_alive():
            if not watchdog.status()["running"]:
                raise RuntimeError("Watchdog unavailable")

            if executor.status()["watchdog_failed"]:
                raise RuntimeError("Permanent supervision failure")

            if executor.status()["hardware_fault"]:
                raise RuntimeError("Motor controller failure")

            time.sleep(0.01)

        if server_errors:
            raise RuntimeError(str(server_errors[0]))

        if not shutdown_requested:
            raise RuntimeError("TCP server stopped unexpectedly")

    except Exception:
        logger.exception("Application failure")
        exit_status = 1

    finally:
        logger.info("Starting controlled shutdown")

        try:
            server.shutdown()

            if server_thread is not None:
                server_thread.join(timeout=3)

                if server_thread.is_alive():
                    raise RuntimeError("TCP server did not terminate")

        except Exception:
            logger.exception("Server shutdown failure")
            exit_status = 1

        try:
            watchdog.stop()

        except Exception:
            logger.exception("Watchdog shutdown failure")
            exit_status = 1

        try:
            executor.close()

        except Exception:
            logger.exception("Executor shutdown failure")
            exit_status = 1

        logger.info(
            "Final watchdog status: %s",
            watchdog.status(),
        )

        logger.info(
            "Application exit status: %s",
            exit_status,
        )

    return exit_status


if __name__ == "__main__":
    raise SystemExit(main())
