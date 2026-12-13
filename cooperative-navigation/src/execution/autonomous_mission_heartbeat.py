"""V420.4.3.3 - Independent mission heartbeat.

Simulation communication only.
No physical actuator access.
"""

import math
import threading
import time

from src.execution.autonomous_mission_client import (
    AutonomousMissionClient,
)


class AutonomousMissionHeartbeat:

    def __init__(
        self,
        client,
        *,
        interval_s=0.2,
    ):

        if type(client) is not AutonomousMissionClient:
            raise TypeError("MISSION_CLIENT_REQUIRED")

        if (
            type(interval_s) not in (int, float)
            or not math.isfinite(interval_s)
            or not 0 < interval_s <= 0.2
        ):
            raise ValueError("INVALID_HEARTBEAT_INTERVAL")

        self.client = client
        self.interval_s = interval_s

        self.lock = threading.RLock()
        self.stop_event = threading.Event()

        self.thread = None
        self.running = False
        self.started = False

        self.cycles = 0
        self.last_ack_ns = None
        self.maximum_ack_gap_ms = 0.0

        self.fault_reason = None

    def fail(self, reason):

        with self.lock:

            if self.fault_reason is None:
                self.fault_reason = str(reason)

            self.running = False
            self.stop_event.set()

        self.client._fail(self.fault_reason)

    def run(self):

        try:

            while not self.stop_event.is_set():

                self.client.request("HEARTBEAT")

                now = time.monotonic_ns()

                with self.lock:

                    if self.last_ack_ns is not None:

                        gap_ms = (
                            now - self.last_ack_ns
                        ) / 1e6

                        self.maximum_ack_gap_ms = max(
                            self.maximum_ack_gap_ms,
                            gap_ms,
                        )

                    self.last_ack_ns = now
                    self.cycles += 1

                self.stop_event.wait(self.interval_s)

        except Exception as exc:  # noqa: BLE001

            self.fail(
                f"HEARTBEAT_FAILED: {exc}"
            )

        finally:

            with self.lock:
                self.running = False
                self.stop_event.set()

    def start(self):

        state = self.client.status()

        with self.lock:

            if self.started or self.stop_event.is_set():
                raise RuntimeError(
                    "HEARTBEAT_RESTART_FORBIDDEN"
                )

            if (
                state["connected"] is not True
                or state["fault_latched"] is True
            ):
                raise RuntimeError(
                    "CLIENT_NOT_AVAILABLE"
                )

            self.started = True
            self.running = True

            self.thread = threading.Thread(
                target=self.run,
                name="autonomous-mission-heartbeat",
                daemon=False,
            )

            try:
                self.thread.start()

            except Exception:
                self.running = False
                self.stop_event.set()
                raise

    def stop(self):

        with self.lock:

            self.stop_event.set()
            thread = self.thread

        if (
            thread is not None
            and thread is not threading.current_thread()
        ):

            thread.join(timeout=2.0)

            if thread.is_alive():

                self.fail(
                    "HEARTBEAT_SHUTDOWN_TIMEOUT"
                )

                raise RuntimeError(
                    "HEARTBEAT_SHUTDOWN_TIMEOUT"
                )

        with self.lock:
            self.running = False

    def status(self):

        with self.lock:

            age_ms = None

            if self.last_ack_ns is not None:

                age_ms = (
                    time.monotonic_ns()
                    - self.last_ack_ns
                ) / 1e6

            return {
                "version": "V420.4.3.3",
                "running": self.running,
                "started": self.started,
                "cycles": self.cycles,
                "interval_ms": self.interval_s * 1000,
                "last_ack_age_ms": age_ms,
                "maximum_ack_gap_ms": (
                    self.maximum_ack_gap_ms
                ),
                "fault_reason": self.fault_reason,
                "physical_commands_sent": 0,
                "physical_motion_enabled": False,
                "navigation_authorized": False,
            }
