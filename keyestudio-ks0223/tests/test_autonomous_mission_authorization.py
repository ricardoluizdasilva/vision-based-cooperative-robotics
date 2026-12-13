"""Offline autonomous mission authorization tests."""

import pytest

from src.communication.autonomous_mission_authorization import (
    AutonomousMissionAuthorization,
)


class FakeClock:

    def __init__(self):
        self.now = 0.0

    def __call__(self):
        return self.now


def create_session(maximum_pulses=10):

    clock = FakeClock()

    model = AutonomousMissionAuthorization(
        maximum_pulses=maximum_pulses,
        clock=clock,
    )

    assert model.start(
        "mission-1",
        operator_confirmed=True,
        healthy=True,
        disarmed=True,
    )[0]

    return model, clock


def authorize(model, command_id="cmd-1"):

    return model.authorize(
        "mission-1",
        command_id,
        "TURN_RIGHT",
        healthy=True,
        disarmed=True,
        perception_valid=True,
    )


def consume(model, command_id="cmd-1"):

    return model.consume(
        "mission-1",
        command_id,
        "TURN_RIGHT",
        healthy=True,
        disarmed=True,
        perception_valid=True,
    )


def stop(model, command_id="cmd-1", visual=True):

    return model.confirm_stop(
        "mission-1",
        command_id,
        healthy=True,
        software_stopped=True,
        disarmed=True,
        visual_stop_verified=visual,
    )


def test_single_operator_authorization_multiple_pulses():

    model, _ = create_session()

    for index in range(3):

        command_id = f"cmd-{index}"

        assert authorize(model, command_id)[0]
        assert consume(model, command_id)[0]
        assert stop(model, command_id)[0]

    assert model.completed_pulses == 3

    assert model.complete(
        "mission-1",
        healthy=True,
        disarmed=True,
        goal_verified=True,
    )[0]

    assert model.terminal
    assert model.completed
    assert model.fault_reason is None


def test_operator_confirmation_required():

    model = AutonomousMissionAuthorization()

    assert not model.start(
        "mission-1",
        operator_confirmed=False,
        healthy=True,
        disarmed=True,
    )[0]

    assert model.terminal


def test_expired_action_authorization():

    model, clock = create_session()

    assert authorize(model)[0]

    clock.now += 0.51

    assert not consume(model)[0]
    assert model.terminal


def test_expired_mission():

    model, clock = create_session()

    clock.now += 60.0

    assert not authorize(model)[0]
    assert model.terminal


def test_duplicate_command():

    model, _ = create_session()

    assert authorize(model)[0]
    assert consume(model)[0]
    assert stop(model)[0]

    assert not authorize(model)[0]
    assert model.terminal


def test_stop_required_before_next_action():

    model, _ = create_session()

    assert authorize(model)[0]
    assert consume(model)[0]

    assert not authorize(model, "cmd-2")[0]
    assert model.terminal


def test_visual_stop_verification_required():

    model, _ = create_session()

    assert authorize(model)[0]
    assert consume(model)[0]

    assert not stop(model, visual=False)[0]
    assert model.terminal


def test_pulse_limit():

    model, _ = create_session(maximum_pulses=1)

    assert authorize(model)[0]
    assert consume(model)[0]
    assert stop(model)[0]

    assert not authorize(model, "cmd-2")[0]
    assert model.terminal


def test_disconnect_latches_session():

    model, _ = create_session()

    model.disconnect()

    assert model.terminal
    assert not authorize(model)[0]


def test_mission_id_mismatch():

    model, _ = create_session()

    assert not model.check_session("wrong-mission")[0]
    assert model.terminal


def test_completion_requires_verified_goal():

    model, _ = create_session()

    assert not model.complete(
        "mission-1",
        healthy=True,
        disarmed=True,
        goal_verified=False,
    )[0]

    assert model.terminal


def test_perception_required_at_consumption():

    model, _ = create_session()

    assert authorize(model)[0]

    assert not model.consume(
        "mission-1",
        "cmd-1",
        "TURN_RIGHT",
        healthy=True,
        disarmed=True,
        perception_valid=False,
    )[0]

    assert model.terminal


@pytest.mark.parametrize("limit", [0, -1, 101, True])
def test_invalid_pulse_limit(limit):

    with pytest.raises(ValueError):

        AutonomousMissionAuthorization(
            maximum_pulses=limit
        )


def test_physical_execution_remains_disabled():

    model, _ = create_session()

    state = model.status()

    assert state["physical_motion_enabled"] is False
    assert state["navigation_authorized"] is False


def test_deadline_check_before_mission():

    model = AutonomousMissionAuthorization()

    assert model.check_deadlines() == (
        True, "MISSION_NOT_STARTED"
    )


def test_deadline_check_idle_mission_expiration():

    model, clock = create_session()

    clock.now += 60.0

    assert model.check_deadlines() == (
        False, "MISSION_EXPIRED"
    )

    assert model.terminal


def test_deadline_check_pending_action_expiration():

    model, clock = create_session()

    assert authorize(model)[0]

    clock.now += 0.5

    assert model.check_deadlines() == (
        False, "ACTION_AUTHORIZATION_EXPIRED"
    )

    assert model.terminal
    assert model.pending is None


def test_deadline_check_valid_session():

    model, clock = create_session()

    clock.now += 1.0

    assert model.check_deadlines() == (
        True, "DEADLINES_VALID"
    )


def test_deadline_check_completed_mission():

    model, clock = create_session()

    assert model.complete(
        "mission-1",
        healthy=True,
        disarmed=True,
        goal_verified=True,
    )[0]

    clock.now += 120.0

    assert model.check_deadlines() == (
        True, "MISSION_COMPLETED"
    )

    assert model.fault_reason is None


def test_deadline_check_latched_fault():

    model, _ = create_session()

    model.fail("TEST_FAULT")

    assert model.check_deadlines()[0] is False
    assert model.fault_reason == "TEST_FAULT"


def test_deadline_check_invalid_clock():

    model, clock = create_session()

    clock.now = float("nan")

    assert model.check_deadlines() == (
        False, "INVALID_CLOCK"
    )

    assert model.terminal
