"""V420.4.4.7a - Temporal safety validation.

Simulated hardware only.
No physical actuator access.
"""

import json
import time

import pytest
from test_autonomous_safety_integration import (
    begin_supervised_mission,
    create_supervised_mission,
)
from test_autonomous_safety_integration import (
    system as system,
)


@pytest.mark.parametrize("trial", range(1, 11))
def test_exp55a_revocation_latency(
    request, trial
):
    system_fixture = request.getfixturevalue("system")

    mission = create_supervised_mission(
        system_fixture, request
    )

    begin_supervised_mission(mission)

    supervisor = mission.supervisor
    authorization = system_fixture["authorization"]
    bridge = system_fixture["bridge"]

    assert mission.heartbeat()

    with supervisor.lock:
        last_heartbeat = supervisor.last_heartbeat

    deadline = (
        last_heartbeat
        + supervisor.heartbeat_timeout_s
    )

    last_negative_sample = None
    first_positive_sample = None
    maximum_poll_gap_ms = 0.0
    previous_sample = None

    observation_deadline = last_heartbeat + 2.0

    while time.monotonic() < observation_deadline:

        before = time.monotonic()
        state = authorization.status()
        after = time.monotonic()

        if previous_sample is not None:

            maximum_poll_gap_ms = max(
                maximum_poll_gap_ms,
                (after - previous_sample) * 1000,
            )

        previous_sample = after

        if (
            state["terminal"]
            and state["fault_reason"] is not None
        ):
            first_positive_sample = after
            break

        last_negative_sample = before

        time.sleep(0.001)

    assert first_positive_sample is not None
    assert last_negative_sample is not None

    supervisor.thread.join(timeout=2.0)

    assert not supervisor.thread.is_alive()

    state = authorization.status()

    assert state["terminal"] is True
    assert state["completed"] is False
    assert state["authorization_pending"] is False
    assert state["active_command"] is None

    assert (
        state["fault_reason"]
        == "COMMUNICATION_TIMEOUT"
    )

    assert bridge.fault_latched is True

    assert supervisor.fault_reason == (
        "COMMUNICATION_TIMEOUT"
    )

    assert not supervisor.communication_valid()

    system_fixture["motor"].move.assert_not_called()

    lower_ms = (
        last_negative_sample - last_heartbeat
    ) * 1000

    upper_ms = (
        first_positive_sample - last_heartbeat
    ) * 1000

    report = {
        "experiment": "EXP55A",
        "trial": trial,
        "clock": "time.monotonic",
        "heartbeat_timeout_ms": (
            supervisor.heartbeat_timeout_s * 1000
        ),
        "supervision_interval_ms": (
            supervisor.interval_s * 1000
        ),
        "revocation_lower_bound_ms": lower_ms,
        "revocation_upper_bound_ms": upper_ms,
        "observation_uncertainty_ms": (
            upper_ms - lower_ms
        ),
        "additional_delay_upper_ms": (
            first_positive_sample - deadline
        ) * 1000,
        "maximum_poll_gap_ms": (
            maximum_poll_gap_ms
        ),
        "supervisor_cycles": supervisor.cycles,
        "fault_reason": state["fault_reason"],
        "physical_commands_sent": 0,
        "result": "PASS",
    }

    print(
        "EXP55A_METRIC",
        json.dumps(report),
        flush=True,
    )

    assert upper_ms >= 500.0
    assert upper_ms < 2000.0
