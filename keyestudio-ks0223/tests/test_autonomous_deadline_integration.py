"""Independent deadline supervision with simulated hardware."""

from test_autonomous_safety_integration import (
    begin_supervised_mission,
    create_supervised_mission,
    wait_until,
)
from test_autonomous_safety_integration import (
    system as system,
)


def test_local_authorization_independent_expiration(
    request, monkeypatch
):

    simulated = request.getfixturevalue("system")

    authorization = simulated["authorization"]

    monkeypatch.setattr(
        authorization,
        "LOCAL_AUTHORIZATION_TIMEOUT_S",
        0.1,
    )

    mission = create_supervised_mission(
        simulated, request
    )

    assert mission.authorize_local(
        "mission-1",
        operator_confirmed=True,
    )[0]

    assert wait_until(
        lambda: simulated["bridge"].fault_latched,
        timeout_s=1.0,
    )

    mission.supervisor.thread.join(timeout=2.0)

    assert not mission.supervisor.thread.is_alive()

    state = authorization.status()

    assert state["terminal"] is True
    assert state["mission_id"] is None
    assert state["fault_reason"] == "LOCAL_AUTHORIZATION_EXPIRED"

    assert mission.start_mission("mission-1")[0] is False

    simulated["motor"].move.assert_not_called()


def test_active_verification_independent_expiration(
    request, monkeypatch
):

    simulated = request.getfixturevalue("system")

    authorization = simulated["authorization"]

    monkeypatch.setattr(
        authorization,
        "ACTION_VERIFICATION_TIMEOUT_S",
        0.1,
    )

    mission = create_supervised_mission(
        simulated, request
    )

    begin_supervised_mission(mission)

    assert mission.heartbeat()

    assert mission.request_action(
        "mission-1",
        "cmd-1",
        "FORWARD",
        simulated_perception_valid=True,
    )[0]

    assert wait_until(
        lambda: simulated["bridge"].fault_latched,
        timeout_s=1.0,
    )

    mission.supervisor.thread.join(timeout=2.0)

    assert not mission.supervisor.thread.is_alive()

    state = authorization.status()

    assert state["terminal"] is True
    assert state["completed"] is False
    assert state["fault_reason"] == "ACTION_VERIFICATION_EXPIRED"
    assert state["active_command"] is None
    assert state["revoked_command"] == "cmd-1"
    assert state["completed_pulses"] == 0

    assert mission.verify_action(
        "mission-1",
        "cmd-1",
        simulated_stop_verified=True,
    )[0] is False

    simulated["motor"].move.assert_not_called()
