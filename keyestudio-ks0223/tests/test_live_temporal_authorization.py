"""Deterministic temporal authorization tests."""

import pytest

from src.communication.live_temporal_authorization import (
    LiveTemporalAuthorization,
)


class FakeClock:

    def __init__(self):
        self.now = 10_000_000_000

    def __call__(self):
        return self.now

    def advance_ms(self, milliseconds):
        self.now += milliseconds * 1_000_000


@pytest.fixture
def system():

    clock = FakeClock()

    model = LiveTemporalAuthorization(clock=clock)

    accepted, grant = model.issue(
        mission_id="mission-1",
        action="TURN_RIGHT",
        operator_confirmed=True,
        healthy=True,
        disarmed=True,
    )

    assert accepted

    payload = {
        "mission_id": "mission-1",
        "action": "TURN_RIGHT",
        "nonce": grant["nonce"],
        "command_id": "command-1",
        "visual_session": "visual-session-1",
        "frame_id": 25,
        "simulated_perception_valid": True,
        "healthy": True,
        "disarmed": True,
    }

    return model, clock, payload


@pytest.mark.parametrize("elapsed", [0, 100, 499])
def test_valid_authorization(system, elapsed):

    model, clock, payload = system

    clock.advance_ms(elapsed)

    accepted, reason = model.consume(**payload)

    assert accepted
    assert reason == "SIMULATED_AUTHORIZATION_CONSUMED"

    state = model.status()

    assert state["authorization_consumed"]
    assert not state["authorization_pending"]
    assert state["terminal"]
    assert state["physical_commands_sent"] == 0


@pytest.mark.parametrize("elapsed", [500, 501, 1000])
def test_expired_authorization(system, elapsed):

    model, clock, payload = system

    clock.advance_ms(elapsed)

    accepted, reason = model.consume(**payload)

    assert not accepted
    assert reason == "AUTHORIZATION_EXPIRED"
    assert not model.status()["authorization_consumed"]


@pytest.mark.parametrize(
    ("field", "value", "expected"),
    [
        ("mission_id", "other-mission", "AUTHORIZATION_MISMATCH"),
        ("action", "TURN_LEFT", "AUTHORIZATION_MISMATCH"),
        ("nonce", "wrong-nonce", "AUTHORIZATION_MISMATCH"),
        ("command_id", "", "INVALID_COMMAND_ID"),
        ("visual_session", "", "INVALID_VISUAL_SESSION"),
        ("frame_id", 0, "INVALID_FRAME_ID"),
        ("frame_id", True, "INVALID_FRAME_ID"),
        ("simulated_perception_valid", False, "INVALID_PERCEPTION"),
        ("healthy", False, "UNSAFE_EXECUTOR_STATE"),
        ("disarmed", False, "UNSAFE_EXECUTOR_STATE"),
    ],
)
def test_invalid_authorization(system, field, value, expected):

    model, _, payload = system

    payload[field] = value

    accepted, reason = model.consume(**payload)

    assert not accepted
    assert reason == expected

    state = model.status()

    assert state["terminal"]
    assert not state["authorization_pending"]
    assert not state["authorization_consumed"]


def test_replay_rejected(system):

    model, _, payload = system

    assert model.consume(**payload)[0]

    assert not model.consume(**payload)[0]


def test_clock_regression(system):

    model, clock, payload = system

    clock.now -= 1

    accepted, reason = model.consume(**payload)

    assert not accepted
    assert reason == "CLOCK_REGRESSION"


def test_deadline_without_consumption(system):

    model, clock, _ = system

    clock.advance_ms(500)

    accepted, reason = model.check_deadline()

    assert not accepted
    assert reason == "AUTHORIZATION_EXPIRED"
    assert not model.status()["authorization_pending"]


def test_disconnect_revokes_authorization(system):

    model, _, payload = system

    model.disconnect()

    assert not model.consume(**payload)[0]

    assert not model.status()["authorization_pending"]


def test_missing_local_confirmation():

    model = LiveTemporalAuthorization()

    accepted, reason = model.issue(
        mission_id="mission-1",
        action="TURN_RIGHT",
        operator_confirmed=False,
        healthy=True,
        disarmed=True,
    )

    assert not accepted
    assert reason == "LOCAL_AUTHORIZATION_DENIED"


def test_physical_operation_disabled(system):

    model, _, payload = system

    assert model.consume(**payload)[0]

    state = model.status()

    assert state["physical_motion_enabled"] is False
    assert state["navigation_authorized"] is False
    assert state["physical_commands_sent"] == 0
