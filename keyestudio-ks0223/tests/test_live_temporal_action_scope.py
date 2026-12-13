"""V420.4.5b - Autonomous action scope tests."""

import pytest

from src.communication.live_temporal_authorization import (
    LiveTemporalAuthorization,
)


def create_grant(scope):

    model = LiveTemporalAuthorization(
        clock=lambda: 1_000_000_000
    )

    accepted, grant = model.issue(
        mission_id="exp58c-mission",
        allowed_actions=scope,
        operator_confirmed=True,
        healthy=True,
        disarmed=True,
    )

    assert accepted

    return model, grant


def consume(model, grant, action):

    return model.consume(
        mission_id="exp58c-mission",
        action=action,
        nonce=grant["nonce"],
        command_id="command-1",
        visual_session="session-1",
        frame_id=100,
        simulated_perception_valid=True,
        healthy=True,
        disarmed=True,
    )


@pytest.mark.parametrize(
    "action",
    ["FORWARD", "TURN_LEFT", "TURN_RIGHT"],
)
def test_autonomous_selection(action):

    model, grant = create_grant(
        ["FORWARD", "TURN_LEFT", "TURN_RIGHT"]
    )

    assert consume(model, grant, action)[0]

    assert model.consumed["action"] == action
    assert model.status()["terminal"]
    assert model.status()["physical_commands_sent"] == 0


@pytest.mark.parametrize(
    "action",
    ["FORWARD", "TURN_LEFT", "INVALID", True, None, []],
)
def test_action_outside_scope(action):

    model, grant = create_grant(["TURN_RIGHT"])

    accepted, reason = consume(
        model, grant, action
    )

    assert not accepted
    assert reason == "AUTHORIZATION_MISMATCH"
    assert not model.status()["authorization_consumed"]


@pytest.mark.parametrize(
    "scope",
    [
        [],
        (),
        ["INVALID"],
        [True],
        ["FORWARD", "INVALID"],
        "FORWARD",
        {"FORWARD": True},
    ],
)
def test_invalid_scope(scope):

    model = LiveTemporalAuthorization()

    accepted, reason = model.issue(
        mission_id="exp58c-mission",
        allowed_actions=scope,
        operator_confirmed=True,
        healthy=True,
        disarmed=True,
    )

    assert not accepted
    assert reason == "INVALID_ACTION_SCOPE"


def test_ambiguous_scope():

    model = LiveTemporalAuthorization()

    accepted, reason = model.issue(
        mission_id="exp58c-mission",
        action="TURN_RIGHT",
        allowed_actions=["FORWARD"],
        operator_confirmed=True,
        healthy=True,
        disarmed=True,
    )

    assert not accepted
    assert reason == "AMBIGUOUS_ACTION_SCOPE"


def test_scope_copied_at_authorization():

    scope = ["TURN_RIGHT"]

    model, grant = create_grant(scope)

    scope.append("FORWARD")

    assert not consume(
        model, grant, "FORWARD"
    )[0]


def test_scope_does_not_allow_second_action():

    model, grant = create_grant(
        ["FORWARD", "TURN_RIGHT"]
    )

    assert consume(
        model, grant, "FORWARD"
    )[0]

    assert not consume(
        model, grant, "TURN_RIGHT"
    )[0]


def test_scope_requires_local_confirmation():

    model = LiveTemporalAuthorization()

    accepted, reason = model.issue(
        mission_id="exp58c-mission",
        allowed_actions=["TURN_RIGHT"],
        operator_confirmed=False,
        healthy=True,
        disarmed=True,
    )

    assert not accepted
    assert reason == "LOCAL_AUTHORIZATION_DENIED"
