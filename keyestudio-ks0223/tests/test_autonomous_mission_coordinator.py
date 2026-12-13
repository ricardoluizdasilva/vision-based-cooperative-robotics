"""Offline autonomous mission coordinator tests."""

import pytest

from src.communication.autonomous_mission_authorization import (
    AutonomousMissionAuthorization,
)
from src.communication.autonomous_mission_coordinator import (
    AutonomousMissionCoordinator,
)


@pytest.fixture
def coordinator():

    return AutonomousMissionCoordinator(
        AutonomousMissionAuthorization()
    )


def start_mission(coordinator):

    assert coordinator.authorize_local(
        "mission-1",
        operator_confirmed=True,
    )[0]

    assert coordinator.start_mission("mission-1")[0]


def action(coordinator, cid="cmd-1"):

    return coordinator.request_action(
        "mission-1",
        cid,
        "FORWARD",
        simulated_perception_valid=True,
    )


def verify(coordinator, cid="cmd-1"):

    return coordinator.verify_action(
        "mission-1",
        cid,
        simulated_stop_verified=True,
    )


def test_complete_simulated_mission(coordinator):

    start_mission(coordinator)

    for index in range(3):

        cid = f"cmd-{index}"

        assert action(coordinator, cid)[0]
        assert verify(coordinator, cid)[0]

    assert coordinator.complete_mission(
        "mission-1",
        simulated_goal_verified=True,
    )[0]

    state = coordinator.status()

    assert state["authorization"]["completed"]
    assert state["authorization"]["completed_pulses"] == 3
    assert state["authorization"]["fault_reason"] is None
    assert state["physical_commands_sent"] == 0


def test_initial_state(coordinator):

    state = coordinator.status()

    assert not state["local_authorization_pending"]
    assert state["authorization"]["mission_id"] is None
    assert state["physical_motion_enabled"] is False
    assert state["navigation_authorized"] is False


def test_start_without_local_authorization(coordinator):

    assert coordinator.start_mission("mission-1") == (
        False, "LOCAL_AUTHORIZATION_REQUIRED"
    )


def test_local_authorization_denied(coordinator):

    assert coordinator.authorize_local(
        "mission-1",
        operator_confirmed=False,
    )[0] is False

    assert coordinator.status()["authorization"]["terminal"]


def test_mission_id_mismatch(coordinator):

    assert coordinator.authorize_local(
        "mission-1",
        operator_confirmed=True,
    )[0]

    assert coordinator.start_mission("mission-2") == (
        False, "MISSION_ID_MISMATCH"
    )


def test_second_action_before_verification(coordinator):

    start_mission(coordinator)

    assert action(coordinator, "cmd-1")[0]

    assert action(coordinator, "cmd-2") == (
        False, "PREVIOUS_STOP_UNCONFIRMED"
    )


def test_duplicate_action(coordinator):

    start_mission(coordinator)

    assert action(coordinator)[0]
    assert verify(coordinator)[0]

    assert action(coordinator)[0] is False

    assert coordinator.status()["authorization"]["terminal"]


def test_invalid_perception(coordinator):

    start_mission(coordinator)

    assert coordinator.request_action(
        "mission-1",
        "cmd-1",
        "FORWARD",
        simulated_perception_valid=False,
    )[0] is False


def test_unconfirmed_stop(coordinator):

    start_mission(coordinator)

    assert action(coordinator)[0]

    assert coordinator.verify_action(
        "mission-1",
        "cmd-1",
        simulated_stop_verified=False,
    ) == (False, "STOP_UNCONFIRMED")


def test_complete_with_unverified_action(coordinator):

    start_mission(coordinator)

    assert action(coordinator)[0]

    assert coordinator.complete_mission(
        "mission-1",
        simulated_goal_verified=True,
    ) == (False, "MOVEMENT_NOT_RESOLVED")


def test_disconnect_revokes_mission(coordinator):

    start_mission(coordinator)

    assert coordinator.disconnect() == (
        False, "COMMUNICATION_LOST"
    )

    assert action(coordinator)[0] is False


def test_disconnect_after_completion(coordinator):

    start_mission(coordinator)

    assert coordinator.complete_mission(
        "mission-1",
        simulated_goal_verified=True,
    )[0]

    assert coordinator.disconnect()[0]

    state = coordinator.status()["authorization"]

    assert state["completed"]
    assert state["fault_reason"] is None


def test_no_physical_operations(coordinator):

    for name in ("arm", "move", "reset"):
        assert not hasattr(coordinator, name)

    assert coordinator.status()["physical_commands_sent"] == 0


def test_unverified_goal(coordinator):

    start_mission(coordinator)

    assert coordinator.complete_mission(
        "mission-1",
        simulated_goal_verified=False,
    ) == (False, "UNSAFE_MISSION_COMPLETION")


def test_local_authorization_not_reusable(coordinator):

    start_mission(coordinator)

    assert coordinator.start_mission("mission-1")[0] is False

    assert coordinator.status()["authorization"]["terminal"]
