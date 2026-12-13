"""V420.4.4.7b.4 - Mission deadline diagnostics.

Offline model only.
"""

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


def create_model():

    clock = ControlledClock()

    authorization = AutonomousMissionAuthorization(
        clock=clock,
        mission_timeout_s=60.0,
    )

    coordinator = AutonomousMissionCoordinator(
        authorization
    )

    return clock, authorization, coordinator


def test_local_authorization_expires_before_start():

    clock, authorization, coordinator = create_model()

    assert coordinator.authorize_local(
        "mission-1",
        operator_confirmed=True,
    )[0]

    clock.now += 30.0

    accepted, reason = coordinator.start_mission(
        "mission-1"
    )

    assert accepted is False
    assert reason == "LOCAL_AUTHORIZATION_EXPIRED"
    assert authorization.terminal
    assert authorization.mission_id is None


def test_local_authorization_expiration_without_start():

    clock, authorization, coordinator = create_model()

    assert coordinator.authorize_local(
        "mission-1",
        operator_confirmed=True,
    )[0]

    clock.now += 30.0

    accepted, reason = coordinator.check_deadlines()

    assert accepted is False
    assert reason == "LOCAL_AUTHORIZATION_EXPIRED"
    assert authorization.terminal


def test_active_action_verification_expires():

    clock, authorization, coordinator = create_model()

    assert coordinator.authorize_local(
        "mission-1",
        operator_confirmed=True,
    )[0]

    assert coordinator.start_mission("mission-1")[0]

    assert coordinator.request_action(
        "mission-1",
        "cmd-1",
        "FORWARD",
        simulated_perception_valid=True,
    )[0]

    clock.now += 2.0

    accepted, reason = coordinator.verify_action(
        "mission-1",
        "cmd-1",
        simulated_stop_verified=True,
    )

    assert accepted is False
    assert reason == "ACTION_VERIFICATION_EXPIRED"

    state = authorization.status()

    assert state["terminal"] is True
    assert state["completed_pulses"] == 0
    assert state["active_command"] is None
    assert state["revoked_command"] == "cmd-1"


def test_active_action_expiration_without_request():

    clock, authorization, coordinator = create_model()

    assert coordinator.authorize_local(
        "mission-1",
        operator_confirmed=True,
    )[0]

    assert coordinator.start_mission("mission-1")[0]

    assert coordinator.request_action(
        "mission-1",
        "cmd-1",
        "FORWARD",
        simulated_perception_valid=True,
    )[0]

    clock.now += 2.0

    accepted, reason = authorization.check_deadlines()

    assert accepted is False
    assert reason == "ACTION_VERIFICATION_EXPIRED"
    assert authorization.terminal


def test_valid_verification_before_deadline():

    clock, authorization, coordinator = create_model()

    assert coordinator.authorize_local(
        "mission-1",
        operator_confirmed=True,
    )[0]

    clock.now += 1.0

    assert coordinator.start_mission("mission-1")[0]

    assert coordinator.request_action(
        "mission-1",
        "cmd-1",
        "FORWARD",
        simulated_perception_valid=True,
    )[0]

    clock.now += 1.0

    assert coordinator.verify_action(
        "mission-1",
        "cmd-1",
        simulated_stop_verified=True,
    )[0]

    assert authorization.completed_pulses == 1
    assert authorization.terminal is False
