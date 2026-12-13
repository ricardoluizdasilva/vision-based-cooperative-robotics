"""V420.4.4.7b.2 - Terminal state diagnostics.

Simulation only. No physical actuator access.
"""

from test_autonomous_safety_integration import (
    begin_supervised_mission,
    create_supervised_mission,
    wait_until,
)
from test_autonomous_safety_integration import (
    system as system,
)


def test_completed_mission_survives_late_heartbeat(request):

    simulated = request.getfixturevalue("system")
    mission = create_supervised_mission(simulated, request)

    begin_supervised_mission(mission)

    assert mission.complete_mission(
        "mission-1",
        simulated_goal_verified=True,
    )[0]

    assert wait_until(
        lambda: not mission.supervisor.status()["running"]
    )

    assert mission.heartbeat() is False

    state = simulated["authorization"].status()

    assert state["completed"] is True
    assert state["terminal"] is True
    assert state["fault_reason"] is None

    simulated["motor"].move.assert_not_called()


def test_timeout_revokes_active_action(request):

    simulated = request.getfixturevalue("system")
    mission = create_supervised_mission(simulated, request)

    begin_supervised_mission(mission)

    assert mission.request_action(
        "mission-1",
        "cmd-1",
        "FORWARD",
        simulated_perception_valid=True,
    )[0]

    assert mission.heartbeat()

    assert wait_until(
        lambda: simulated["bridge"].fault_latched
    )

    mission.supervisor.thread.join(timeout=2)

    assert not mission.supervisor.thread.is_alive()

    state = simulated["authorization"].status()

    assert state["terminal"] is True
    assert state["completed"] is False
    assert state["authorization_pending"] is False

    assert mission.verify_action(
        "mission-1",
        "cmd-1",
        simulated_stop_verified=True,
    )[0] is False

    simulated["motor"].move.assert_not_called()


def test_no_active_command_after_revocation(request):

    simulated = request.getfixturevalue("system")
    mission = create_supervised_mission(simulated, request)

    begin_supervised_mission(mission)

    assert mission.request_action(
        "mission-1",
        "cmd-1",
        "FORWARD",
        simulated_perception_valid=True,
    )[0]

    mission.supervisor.fail("TEST_REVOCATION")

    state = simulated["authorization"].status()

    assert state["terminal"] is True
    assert state["active_command"] is None

    simulated["motor"].move.assert_not_called()


def test_no_simulated_action_after_revocation(request):

    simulated = request.getfixturevalue("system")
    mission = create_supervised_mission(simulated, request)

    begin_supervised_mission(mission)

    assert mission.request_action(
        "mission-1",
        "cmd-1",
        "FORWARD",
        simulated_perception_valid=True,
    )[0]

    mission.supervisor.fail("TEST_REVOCATION")

    state = mission.coordinator.status()

    assert state["authorization"]["terminal"] is True
    assert state["simulated_action"] is None

    simulated["motor"].move.assert_not_called()


def test_completed_and_fault_are_mutually_exclusive(request):

    simulated = request.getfixturevalue("system")
    mission = create_supervised_mission(simulated, request)

    begin_supervised_mission(mission)

    assert mission.complete_mission(
        "mission-1",
        simulated_goal_verified=True,
    )[0]

    mission.supervisor.fail("LATE_TEST_FAILURE")

    state = simulated["authorization"].status()

    assert state["terminal"] is True

    assert not (
        state["completed"]
        and state["fault_reason"] is not None
    )

    simulated["motor"].move.assert_not_called()


def test_revoked_command_traceability(request):

    simulated = request.getfixturevalue("system")
    mission = create_supervised_mission(simulated, request)

    begin_supervised_mission(mission)

    assert mission.request_action(
        "mission-1",
        "cmd-1",
        "FORWARD",
        simulated_perception_valid=True,
    )[0]

    mission.supervisor.fail("TEST_REVOCATION")

    state = simulated["authorization"].status()

    assert state["active_command"] is None
    assert state["active_action"] is None
    assert state["revoked_command"] == "cmd-1"
    assert state["completed_pulses"] == 0
    assert state["fault_reason"] == "TEST_REVOCATION"

    simulated["motor"].move.assert_not_called()


def test_completion_history_preserved_after_fault(request):

    simulated = request.getfixturevalue("system")
    mission = create_supervised_mission(simulated, request)

    begin_supervised_mission(mission)

    assert mission.complete_mission(
        "mission-1",
        simulated_goal_verified=True,
    )[0]

    mission.supervisor.fail("FIRST_LATE_FAULT")
    mission.supervisor.fail("SECOND_LATE_FAULT")

    state = simulated["authorization"].status()

    assert state["completed"] is True
    assert state["terminal"] is True
    assert state["fault_reason"] is None

    assert (
        state["post_completion_fault_reason"]
        == "FIRST_LATE_FAULT"
    )

    assert simulated["bridge"].fault_latched is True

    simulated["motor"].move.assert_not_called()


def test_heartbeat_immediately_after_completion(request):

    simulated = request.getfixturevalue("system")
    mission = create_supervised_mission(simulated, request)

    begin_supervised_mission(mission)

    authorization = simulated["authorization"]

    with authorization.lock:

        assert mission.coordinator.complete_mission(
            "mission-1",
            simulated_goal_verified=True,
        )[0]

        assert mission.heartbeat() is False

    state = authorization.status()

    assert state["completed"] is True
    assert state["fault_reason"] is None

    simulated["motor"].move.assert_not_called()


def test_verified_action_not_reported_as_revoked(request):

    simulated = request.getfixturevalue("system")
    mission = create_supervised_mission(simulated, request)

    begin_supervised_mission(mission)

    assert mission.request_action(
        "mission-1",
        "cmd-1",
        "FORWARD",
        simulated_perception_valid=True,
    )[0]

    assert mission.verify_action(
        "mission-1",
        "cmd-1",
        simulated_stop_verified=True,
    )[0]

    mission.supervisor.fail("TEST_REVOCATION")

    state = simulated["authorization"].status()

    assert state["completed_pulses"] == 1
    assert state["revoked_command"] is None
    assert state["active_command"] is None
    assert state["active_action"] is None

    simulated["motor"].move.assert_not_called()
