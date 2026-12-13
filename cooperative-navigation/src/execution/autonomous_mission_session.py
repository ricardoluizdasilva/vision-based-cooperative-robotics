"""V420.4.3.4 - Autonomous mission session management.

Logical simulation only.
Physical movement remains disabled.
"""

import threading

from src.execution.autonomous_mission_client import (
    AutonomousMissionClient,
)
from src.execution.autonomous_mission_heartbeat import (
    AutonomousMissionHeartbeat,
)


class AutonomousMissionSession:

    def __init__(self, client, heartbeat):

        if type(client) is not AutonomousMissionClient:
            raise TypeError("MISSION_CLIENT_REQUIRED")

        if type(heartbeat) is not AutonomousMissionHeartbeat:
            raise TypeError("MISSION_HEARTBEAT_REQUIRED")

        if heartbeat.client is not client:
            raise ValueError("CLIENT_MISMATCH")

        self.client = client
        self.heartbeat = heartbeat

        self.lock = threading.RLock()

        self.state = "IDLE"
        self.mission_id = None
        self.pending_action_id = None

        self.completed_actions = 0
        self.completed = False
        self.fault_reason = None

    def fail(self, reason):

        with self.lock:

            if self.fault_reason is None:
                self.fault_reason = str(reason)

            self.state = "FAULT"

            try:
                self.client._fail(self.fault_reason)
            finally:
                self.heartbeat.stop()

    def require_state(self, expected):

        if self.state != expected:

            reason = (
                f"INVALID_SESSION_STATE: "
                f"{self.state}, expected={expected}"
            )

            self.fail(reason)

            raise RuntimeError(reason)

    def check_communication(self):

        client = self.client.status()
        heartbeat = self.heartbeat.status()

        if (
            client["connected"] is not True
            or client["fault_latched"] is True
            or heartbeat["running"] is not True
            or heartbeat["fault_reason"] is not None
        ):

            self.fail("COMMUNICATION_NOT_AVAILABLE")

            raise RuntimeError(
                "COMMUNICATION_NOT_AVAILABLE"
            )

    def connect(self):

        with self.lock:

            self.require_state("IDLE")

            try:

                response = self.client.connect()

                self.heartbeat.start()

                self.state = "CONNECTED"

                return response

            except BaseException as exc:

                self.fail(f"SESSION_CONNECT_FAILED: {exc}")

                raise

    def start_mission(self, mission_id):

        with self.lock:

            self.require_state("CONNECTED")

            try:

                self.check_communication()

                response = self.client.request(
                    "MISSION_START",
                    {
                        "mission_id": mission_id,
                    },
                )

                self.mission_id = mission_id
                self.state = "MISSION_ACTIVE"

                return response

            except BaseException as exc:

                self.fail(f"MISSION_START_FAILED: {exc}")

                raise

    def request_action(
        self,
        action,
        *,
        simulated_perception_valid,
    ):

        with self.lock:

            self.require_state("MISSION_ACTIVE")

            try:

                self.check_communication()

                response = self.client.request(
                    "MISSION_ACTION",
                    {
                        "mission_id": self.mission_id,
                        "action": action,
                        "simulated_perception_valid": (
                            simulated_perception_valid
                        ),
                    },
                )

                self.pending_action_id = (
                    response["command_id"]
                )

                self.state = "VERIFY_PENDING"

                return response

            except BaseException as exc:

                self.fail(f"ACTION_FAILED: {exc}")

                raise

    def verify_action(
        self,
        *,
        simulated_stop_verified,
    ):

        with self.lock:

            self.require_state("VERIFY_PENDING")

            try:

                self.check_communication()

                response = self.client.request(
                    "MISSION_VERIFY",
                    {
                        "mission_id": self.mission_id,
                        "action_command_id": (
                            self.pending_action_id
                        ),
                        "simulated_stop_verified": (
                            simulated_stop_verified
                        ),
                    },
                )

                self.pending_action_id = None
                self.completed_actions += 1

                self.state = "MISSION_ACTIVE"

                return response

            except BaseException as exc:

                self.fail(f"VERIFICATION_FAILED: {exc}")

                raise

    def complete_mission(
        self,
        *,
        simulated_goal_verified,
    ):

        with self.lock:

            self.require_state("MISSION_ACTIVE")

            try:

                self.check_communication()

                self.heartbeat.stop()

                if self.heartbeat.status()["fault_reason"]:
                    raise RuntimeError(
                        "HEARTBEAT_SHUTDOWN_FAILED"
                    )

                response = self.client.request(
                    "MISSION_COMPLETE",
                    {
                        "mission_id": self.mission_id,
                        "simulated_goal_verified": (
                            simulated_goal_verified
                        ),
                    },
                )

                self.completed = True
                self.state = "COMPLETED"

                self.client.close()

                return response

            except BaseException as exc:

                self.fail(f"COMPLETION_FAILED: {exc}")

                raise

    def abort(self):

        with self.lock:

            if self.state in {"COMPLETED", "CLOSED"}:
                return

            try:

                self.heartbeat.stop()

                if self.client.connected:

                    self.client.request("STOP")

            finally:

                self.fail("MISSION_ABORTED")

    def close(self):

        with self.lock:

            if self.state in {
                "CONNECTED",
                "MISSION_ACTIVE",
                "VERIFY_PENDING",
            }:

                self.abort()

                return

            self.heartbeat.stop()
            self.client.close()

            if self.state not in {"FAULT", "COMPLETED"}:
                self.state = "CLOSED"

    def status(self):

        with self.lock:

            return {
                "version": "V420.4.3.4",
                "mode": "MISSION_SESSION_SIMULATION",
                "state": self.state,
                "mission_id": self.mission_id,
                "pending_action_id": self.pending_action_id,
                "completed_actions": self.completed_actions,
                "completed": self.completed,
                "fault_reason": self.fault_reason,
                "client": self.client.status(),
                "heartbeat": self.heartbeat.status(),
                "physical_commands_sent": 0,
                "physical_motion_enabled": False,
                "navigation_authorized": False,
            }
