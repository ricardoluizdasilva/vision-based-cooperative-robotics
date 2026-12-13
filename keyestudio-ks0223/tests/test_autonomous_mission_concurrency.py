"""V420.4.4.7b.2 - Mission transition diagnostics.

Simulated hardware exclusively.
"""

from test_autonomous_safety_integration import (
    begin_supervised_mission,
    create_supervised_mission,
)
from test_autonomous_safety_integration import (
    system as system,
)


def test_exp55c_communication_expires_before_action(
    request, monkeypatch
):
    simulated = request.getfixturevalue("system")

    mission = create_supervised_mission(
        simulated, request
    )

    begin_supervised_mission(mission)

    original = mission.check_active_session

    def expire_after_validation():

        result = original()

        assert result[0]

        with mission.supervisor.lock:
            mission.supervisor.last_heartbeat -= 1.0

        return result

    monkeypatch.setattr(
        mission,
        "check_active_session",
        expire_after_validation,
    )

    accepted, _ = mission.request_action(
        "mission-1",
        "cmd-1",
        "FORWARD",
        simulated_perception_valid=True,
    )

    assert accepted is False

    simulated["motor"].move.assert_not_called()


def test_exp55d_communication_expires_before_completion(
    request, monkeypatch
):
    simulated = request.getfixturevalue("system")

    mission = create_supervised_mission(
        simulated, request
    )

    begin_supervised_mission(mission)

    original = mission.check_active_session

    def expire_after_validation():

        result = original()

        assert result[0]

        with mission.supervisor.lock:
            mission.supervisor.last_heartbeat -= 1.0

        return result

    monkeypatch.setattr(
        mission,
        "check_active_session",
        expire_after_validation,
    )

    accepted, _ = mission.complete_mission(
        "mission-1",
        simulated_goal_verified=True,
    )

    assert accepted is False

    state = simulated["authorization"].status()

    assert state["completed"] is False

    simulated["motor"].move.assert_not_called()


def test_exp55e_fault_reason_consistency(request):

    simulated = request.getfixturevalue("system")

    mission = create_supervised_mission(
        simulated, request
    )

    begin_supervised_mission(mission)

    simulated["authorization"].fail(
        "FIRST_FAULT"
    )

    mission.supervisor.fail(
        "SECOND_FAULT"
    )

    assert (
        simulated["authorization"].fault_reason
        == "FIRST_FAULT"
    )

    assert (
        mission.supervisor.fault_reason
        == "FIRST_FAULT"
    )

    assert (
        simulated["guard"].fault_reason
        == "FIRST_FAULT"
    )

    assert (
        simulated["bridge"].fault_reason
        == "FIRST_FAULT"
    )

    simulated["motor"].move.assert_not_called()
