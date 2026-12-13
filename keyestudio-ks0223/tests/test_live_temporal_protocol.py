"""V420.4.5b - Temporal KRCP protocol integration tests."""

import json
import uuid
from unittest.mock import patch

import pytest

from src.communication.live_temporal_protocol import (
    LiveTemporalProtocol,
)
from src.communication.supervised_autonomous_mission import (
    SupervisedAutonomousMission,
)

MISSION_ID = "exp58c-test"


class FakeClock:

    def __init__(self):
        self.now = 1_000_000_000

    def __call__(self):
        return self.now

    def advance_ms(self, milliseconds):
        self.now += milliseconds * 1_000_000


@pytest.fixture
def system():

    clock = FakeClock()

    # Real protocol and temporal model.
    # Mission operations mocked at the integration boundary.
    mission = object.__new__(
        SupervisedAutonomousMission
    )

    with (
        patch.object(
            mission,
            "start_mission",
            return_value=(
                True,
                "SIMULATED_MISSION_STARTED",
            ),
        ),
        patch.object(
            mission,
            "check_active_session",
            return_value=(True, "SAFE_SIMULATION_STATE"),
        ),
        patch.object(
            mission,
            "request_action",
            return_value=(
                True,
                "SIMULATED_ACTION_ACCEPTED",
            ),
        ),
        patch.object(
            mission,
            "fail",
            side_effect=lambda reason: (False, reason),
        ),
        patch.object(
            mission,
            "disconnect",
            return_value=(False, "COMMUNICATION_LOST"),
        ),
    ):

        protocol = LiveTemporalProtocol(
            mission,
            mission_id=MISSION_ID,
            operator_confirmed=True,
            clock=clock,
        )

        yield protocol, mission, clock


def send(protocol, command, payload=None, command_id=None):

    request = {
        "protocol_version": 1,
        "robot_id": "keyestudio",
        "command_id": command_id or uuid.uuid4().hex,
        "command": command,
        "payload": payload or {},
    }

    return protocol.process_message(
        (json.dumps(request) + "\n").encode()
    )


def start(protocol):

    response = send(
        protocol,
        "MISSION_START",
        {"mission_id": MISSION_ID},
    )

    assert response["status"] == "ACK"


def challenge(protocol):

    start(protocol)

    response = send(
        protocol,
        "MISSION_CHALLENGE",
        {"mission_id": MISSION_ID},
    )

    assert response["status"] == "ACK"

    return response["payload"]


def live_payload(grant):

    return {
        "mission_id": MISSION_ID,
        "action": "TURN_RIGHT",
        "nonce": grant["nonce"],
        "visual_session": "visual-session-1",
        "frame_id": 100,
        "simulated_perception_valid": True,
    }


@pytest.mark.parametrize("elapsed", [0, 100, 499])
def test_valid_live_action(system, elapsed):

    protocol, mission, clock = system

    grant = challenge(protocol)

    clock.advance_ms(elapsed)

    response = send(
        protocol,
        "MISSION_ACTION_LIVE",
        live_payload(grant),
    )

    assert response["status"] == "ACK"

    assert response["payload"]["reason"] == (
        "SIMULATED_LIVE_ACTION_ACCEPTED"
    )

    assert response["payload"]["physical_commands_sent"] == 0
    assert response["payload"]["physical_motion_enabled"] is False
    assert response["payload"]["navigation_authorized"] is False

    mission.request_action.assert_called_once()

    assert protocol.temporal.consumed is not None
    assert protocol.temporal.pending is None


@pytest.mark.parametrize("elapsed", [500, 501, 1000])
def test_expired_challenge(system, elapsed):

    protocol, mission, clock = system

    grant = challenge(protocol)

    clock.advance_ms(elapsed)

    response = send(
        protocol,
        "MISSION_ACTION_LIVE",
        live_payload(grant),
    )

    assert response["status"] == "ERROR"

    assert protocol.temporal.fault_reason == (
        "AUTHORIZATION_EXPIRED"
    )

    mission.request_action.assert_not_called()


def test_legacy_action_cannot_bypass_challenge(system):

    protocol, mission, _ = system

    start(protocol)

    response = send(
        protocol,
        "MISSION_ACTION",
        {
            "mission_id": MISSION_ID,
            "action": "TURN_RIGHT",
            "simulated_perception_valid": True,
        },
    )

    assert response["status"] == "ERROR"

    mission.request_action.assert_not_called()


def test_legacy_action_blocked_after_challenge(system):

    protocol, mission, _ = system

    challenge(protocol)

    response = send(
        protocol,
        "MISSION_ACTION",
        {
            "mission_id": MISSION_ID,
            "action": "TURN_RIGHT",
            "simulated_perception_valid": True,
        },
    )

    assert response["status"] == "ERROR"

    assert protocol.temporal.pending is None

    mission.request_action.assert_not_called()


def test_challenge_requires_started_mission(system):

    protocol, mission, _ = system

    response = send(
        protocol,
        "MISSION_CHALLENGE",
        {"mission_id": MISSION_ID},
    )

    assert response["status"] == "ERROR"

    mission.request_action.assert_not_called()


def test_live_action_requires_challenge(system):

    protocol, mission, _ = system

    start(protocol)

    response = send(
        protocol,
        "MISSION_ACTION_LIVE",
        live_payload({"nonce": "missing-challenge"}),
    )

    assert response["status"] == "ERROR"

    mission.request_action.assert_not_called()


@pytest.mark.parametrize(
    ("field", "value"),
    [
        ("nonce", "incorrect-nonce"),
        ("mission_id", "other-mission"),
        ("action", "INVALID"),
        ("frame_id", 0),
        ("frame_id", True),
        ("visual_session", ""),
        ("simulated_perception_valid", False),
    ],
)
def test_invalid_live_payload(system, field, value):

    protocol, mission, _ = system

    grant = challenge(protocol)

    payload = live_payload(grant)

    payload[field] = value

    response = send(
        protocol,
        "MISSION_ACTION_LIVE",
        payload,
    )

    assert response["status"] == "ERROR"

    mission.request_action.assert_not_called()

    assert protocol.temporal.pending is None


def test_replayed_authorization(system):

    protocol, mission, _ = system

    grant = challenge(protocol)

    payload = live_payload(grant)

    first = send(
        protocol,
        "MISSION_ACTION_LIVE",
        payload,
    )

    assert first["status"] == "ACK"

    second = send(
        protocol,
        "MISSION_ACTION_LIVE",
        payload,
    )

    assert second["status"] == "ERROR"

    mission.request_action.assert_called_once()


def test_second_challenge_rejected(system):

    protocol, mission, _ = system

    challenge(protocol)

    response = send(
        protocol,
        "MISSION_CHALLENGE",
        {"mission_id": MISSION_ID},
    )

    assert response["status"] == "ERROR"

    assert protocol.temporal.pending is None

    mission.request_action.assert_not_called()


def test_stop_revokes_pending_challenge(system):

    protocol, mission, _ = system

    grant = challenge(protocol)

    response = send(protocol, "STOP")

    assert response["status"] == "ACK"

    assert protocol.temporal.pending is None

    response = send(
        protocol,
        "MISSION_ACTION_LIVE",
        live_payload(grant),
    )

    assert response["status"] == "ERROR"

    mission.request_action.assert_not_called()


def test_disconnect_revokes_challenge(system):

    protocol, mission, _ = system

    grant = challenge(protocol)

    protocol.invalidate_session()

    response = send(
        protocol,
        "MISSION_ACTION_LIVE",
        live_payload(grant),
    )

    assert response["status"] == "ERROR"

    mission.request_action.assert_not_called()


def test_unsafe_state_rejects_live_action(system):

    protocol, mission, _ = system

    grant = challenge(protocol)

    mission.check_active_session.return_value = (
        False,
        "EXECUTOR_UNHEALTHY",
    )

    response = send(
        protocol,
        "MISSION_ACTION_LIVE",
        live_payload(grant),
    )

    assert response["status"] == "ERROR"

    mission.request_action.assert_not_called()


def test_remote_arm_move_reset_forbidden(system):

    protocol, mission, _ = system

    for command in ("ARM", "MOVE", "RESET"):

        response = send(protocol, command)

        assert response["status"] == "ERROR"

    mission.request_action.assert_not_called()
