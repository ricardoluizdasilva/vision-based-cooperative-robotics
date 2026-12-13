"""V420.4.4.7a - Deterministic safety boundary tests."""

import pytest

from src.communication.autonomous_mission_authorization import (
    AutonomousMissionAuthorization,
)
from src.communication.autonomous_mission_coordinator import (
    AutonomousMissionCoordinator,
)


class ControlledClock:

    def __init__(self):
        self.now = 100.0

    def __call__(self):
        return self.now


def create_authorization():

    clock = ControlledClock()

    authorization = AutonomousMissionAuthorization(
        clock=clock,
        mission_timeout_s=10.0,
    )

    assert authorization.start(
        "mission-1",
        operator_confirmed=True,
        healthy=True,
        disarmed=True,
    )[0]

    return clock, authorization


def test_exp55b_exact_mission_deadline():

    clock, authorization = create_authorization()

    clock.now = authorization.expires_at

    accepted, reason = authorization.check_session(
        "mission-1"
    )

    assert accepted is False
    assert reason == "MISSION_EXPIRED"
    assert authorization.terminal


@pytest.mark.parametrize(
    "invalid_time",
    [float("nan"), float("inf"), float("-inf")],
)
def test_exp55b_invalid_clock_rejects_action(
    invalid_time,
):

    clock, authorization = create_authorization()

    clock.now = invalid_time

    accepted, _ = authorization.authorize(
        "mission-1",
        "cmd-1",
        "FORWARD",
        healthy=True,
        disarmed=True,
        perception_valid=True,
    )

    assert accepted is False
    assert authorization.terminal
    assert authorization.pending is None


def test_exp55b_clock_regression_rejects_action():

    clock, authorization = create_authorization()

    clock.now -= 1.0

    accepted, _ = authorization.authorize(
        "mission-1",
        "cmd-1",
        "FORWARD",
        healthy=True,
        disarmed=True,
        perception_valid=True,
    )

    assert accepted is False
    assert authorization.terminal


def test_exp55e_first_failure_returned():

    _, authorization = create_authorization()

    assert authorization.fail(
        "FIRST_FAULT"
    ) == (False, "FIRST_FAULT")

    assert authorization.fail(
        "SECOND_FAULT"
    ) == (False, "FIRST_FAULT")

    assert authorization.fault_reason == (
        "FIRST_FAULT"
    )


def test_exp55f_reauthorization_rejected():

    _, authorization = create_authorization()

    authorization.fail("TEST_FAILURE")

    coordinator = AutonomousMissionCoordinator(
        authorization
    )

    assert coordinator.authorize_local(
        "mission-2",
        operator_confirmed=True,
    )[0] is False

    assert coordinator.start_mission(
        "mission-2"
    )[0] is False

    assert authorization.terminal


def test_exp55f_action_after_revocation_rejected():

    _, authorization = create_authorization()

    authorization.fail("TEST_FAILURE")

    accepted, _ = authorization.authorize(
        "mission-1",
        "cmd-2",
        "FORWARD",
        healthy=True,
        disarmed=True,
        perception_valid=True,
    )

    assert accepted is False
    assert authorization.pending is None


@pytest.mark.parametrize(
    "invalid_time",
    [float("nan"), float("inf"), float("-inf")],
)
def test_exp55b_invalid_clock_at_start(invalid_time):

    clock = ControlledClock()
    clock.now = invalid_time

    authorization = AutonomousMissionAuthorization(
        clock=clock,
    )

    assert authorization.start(
        "mission-1",
        operator_confirmed=True,
        healthy=True,
        disarmed=True,
    ) == (False, "INVALID_CLOCK")

    assert authorization.terminal
    assert authorization.mission_id is None


@pytest.mark.parametrize(
    "invalid_time",
    [float("nan"), float("inf"), float("-inf")],
)
def test_exp55b_invalid_clock_at_consumption(
    invalid_time,
):

    clock, authorization = create_authorization()

    assert authorization.authorize(
        "mission-1",
        "cmd-1",
        "FORWARD",
        healthy=True,
        disarmed=True,
        perception_valid=True,
    )[0]

    clock.now = invalid_time

    assert authorization.consume(
        "mission-1",
        "cmd-1",
        "FORWARD",
        healthy=True,
        disarmed=True,
        perception_valid=True,
    ) == (False, "INVALID_CLOCK")

    assert authorization.pending is None
    assert authorization.active is None
    assert authorization.terminal


def test_exp55b_clock_exception():

    _, authorization = create_authorization()

    def broken_clock():
        raise RuntimeError("CLOCK_FAILURE")

    authorization.clock = broken_clock

    assert authorization.check_session(
        "mission-1"
    ) == (False, "INVALID_CLOCK")

    assert authorization.terminal


def test_exp55b_clock_regression_reason():

    clock, authorization = create_authorization()

    clock.now -= 1.0

    assert authorization.check_session(
        "mission-1"
    ) == (False, "CLOCK_REGRESSION")

    assert authorization.terminal


def test_exp55b_exact_action_deadline():

    clock, authorization = create_authorization()

    assert authorization.authorize(
        "mission-1",
        "cmd-1",
        "FORWARD",
        healthy=True,
        disarmed=True,
        perception_valid=True,
    )[0]

    clock.now = authorization.pending["expires_at"]

    assert authorization.consume(
        "mission-1",
        "cmd-1",
        "FORWARD",
        healthy=True,
        disarmed=True,
        perception_valid=True,
    ) == (False, "ACTION_AUTHORIZATION_EXPIRED")

    assert authorization.terminal
    assert authorization.active is None
