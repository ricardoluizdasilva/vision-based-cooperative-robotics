"""V420.4.2.2.1 - Autonomous safety integration.

Real safety components with simulated hardware.
No physical GPIO initialization.
"""

import json
import socket
import threading
import time
from concurrent.futures import ThreadPoolExecutor
from unittest.mock import MagicMock

import pytest

from src.communication.autonomous_mission_authorization import (
    AutonomousMissionAuthorization,
)
from src.communication.autonomous_mission_coordinator import (
    AutonomousMissionCoordinator,
)
from src.communication.autonomous_mission_protocol import (
    AutonomousMissionProtocol,
)
from src.communication.autonomous_mission_safety_guard import (
    AutonomousMissionSafetyGuard,
)
from src.communication.autonomous_mission_server import (
    AutonomousMissionServer,
)
from src.communication.autonomous_mission_supervisor import (
    AutonomousMissionSupervisor,
)
from src.communication.navigation_executor_state import (
    NavigationExecutorState,
)
from src.communication.navigation_safety_bridge import (
    NavigationSafetyBridge,
)
from src.communication.supervised_autonomous_mission import (
    SupervisedAutonomousMission,
)
from src.control.guarded_executor import WatchdogAdapter
from src.control.power_monitor import PowerMonitor
from src.control.safety_executor import (
    SafetyExecutor,
    SafetySupervisorAdapter,
)
from src.control.watchdog import Watchdog


@pytest.fixture
def system(request):

    motor = MagicMock()

    executor = SafetyExecutor(
        motor_factory=lambda: motor,
        watchdog_timeout=0.5,
        supervision_timeout=0.05,
    )

    request.addfinalizer(executor.close)
    executor.start()

    primary = Watchdog(
        WatchdogAdapter(executor),
        interval_s=0.01,
    )

    request.addfinalizer(primary.stop)
    primary.start()

    power = PowerMonitor(
        on_fault=executor.power_fault,
        reader=lambda: 0,
        interval_s=0.01,
    )

    request.addfinalizer(power.stop)
    power.start()

    secondary = Watchdog(
        SafetySupervisorAdapter(executor),
        interval_s=0.01,
    )

    request.addfinalizer(secondary.stop)
    secondary.start()

    deadline = time.monotonic() + 2.0

    while time.monotonic() < deadline:

        state = executor.status()

        if (
            state["supervision_valid"]
            and primary.status()["running"]
            and primary.status()["cycles"] > 0
            and secondary.status()["running"]
            and secondary.status()["cycles"] > 0
            and power.status()["healthy"]
        ):
            break

        time.sleep(0.001)

    else:
        pytest.fail("SAFETY_STARTUP_TIMEOUT")

    executor.enable_safety(power, secondary)

    authorization = AutonomousMissionAuthorization()
    bridge = NavigationSafetyBridge(executor)
    observed = NavigationExecutorState(bridge)

    guard = AutonomousMissionSafetyGuard(
        authorization,
        observed,
        bridge,
    )

    assert observed.read()["disarmed"] is True

    return {
        "motor": motor,
        "executor": executor,
        "authorization": authorization,
        "bridge": bridge,
        "observed": observed,
        "guard": guard,
        "power": power,
    }


def test_healthy_initial_state(system):

    state = system["guard"].inspect()

    assert state["executor"]["healthy"] is True
    assert state["executor"]["disarmed"] is True
    assert state["fault_reason"] is None
    assert state["physical_motion_enabled"] is False
    assert state["navigation_authorized"] is False


def test_explicit_abort_propagates(system):

    guard = system["guard"]

    accepted, reason = guard.abort("TEST_ABORT")

    assert accepted is False
    assert reason == "TEST_ABORT"

    assert system["authorization"].terminal is True
    assert system["bridge"].fault_latched is True

    state = system["executor"].status()

    assert state["permanent_fault"] is not None


def test_model_fault_propagates(system):

    system["authorization"].fail(
        "INVALID_PERCEPTION"
    )

    state = system["guard"].inspect()

    assert state["fault_reason"] == "INVALID_PERCEPTION"
    assert system["bridge"].fault_latched is True

    assert (
        system["executor"].status()["permanent_fault"]
        is not None
    )


def test_disconnect_propagates(system):

    accepted, reason = system["guard"].disconnect()

    assert accepted is False
    assert reason == "COMMUNICATION_LOST"

    assert system["authorization"].terminal
    assert system["bridge"].fault_latched

    assert (
        system["executor"].status()["permanent_fault"]
        is not None
    )


def test_original_fault_preserved(system):

    guard = system["guard"]

    guard.abort("FIRST_FAULT")
    guard.abort("SECOND_FAULT")

    assert guard.fault_reason == "FIRST_FAULT"

    assert (
        system["authorization"].fault_reason
        == "FIRST_FAULT"
    )

    assert (
        system["bridge"].fault_reason
        == "FIRST_FAULT"
    )


def test_unhealthy_executor_blocks_model(system):

    system["executor"].supervisor_fault()

    state = system["guard"].inspect()

    assert state["executor"]["healthy"] is False
    assert system["authorization"].terminal is True
    assert system["bridge"].fault_latched is True


def test_no_reauthorization_after_abort(system):

    system["guard"].abort("TEST_ABORT")

    accepted, _ = system["authorization"].start(
        "new-mission",
        operator_confirmed=True,
        healthy=True,
        disarmed=True,
    )

    assert accepted is False


def test_no_motor_movement(system):

    system["guard"].inspect()
    system["guard"].abort("TEST_ABORT")

    system["motor"].move.assert_not_called()


def test_bridge_rejects_physical_commands(system):

    bridge = system["bridge"]

    assert bridge.arm() is False
    assert bridge.move(30, 30, 100) is False
    assert bridge.reset() is False

    system["motor"].move.assert_not_called()


def wait_until(predicate, timeout_s=2.0):

    deadline = time.monotonic() + timeout_s

    while time.monotonic() < deadline:

        if predicate():
            return True

        time.sleep(0.005)

    return False


def start_supervisor(system, request, **kwargs):

    supervisor = AutonomousMissionSupervisor(
        system["guard"],
        **kwargs,
    )

    request.addfinalizer(supervisor.stop)

    supervisor.start()

    return supervisor


def test_supervisor_independent_cycles(system, request):

    supervisor = start_supervisor(system, request)

    assert wait_until(
        lambda: supervisor.status()["cycles"] >= 3
    )

    assert supervisor.status()["running"] is True

    assert supervisor.heartbeat() is True


def test_supervisor_heartbeat_timeout(system, request):

    supervisor = start_supervisor(
        system,
        request,
        heartbeat_timeout_s=0.1,
    )

    assert wait_until(
        lambda: system["bridge"].fault_latched
    )

    assert (
        supervisor.fault_reason
        == "COMMUNICATION_TIMEOUT"
    )

    assert supervisor.heartbeat() is False
    assert system["authorization"].terminal


def test_supervisor_model_fault(system, request):

    supervisor = start_supervisor(system, request)

    system["authorization"].fail(
        "TEST_MODEL_FAILURE"
    )

    assert wait_until(
        lambda: system["bridge"].fault_latched
    )

    assert supervisor.fault_reason == "TEST_MODEL_FAILURE"


def test_supervisor_executor_fault(system, request):

    supervisor = start_supervisor(system, request)

    system["executor"].supervisor_fault()

    assert wait_until(
        lambda: supervisor.fault_reason is not None
    )

    assert system["authorization"].terminal
    assert system["bridge"].fault_latched


def test_supervisor_restart_forbidden(system, request):

    supervisor = start_supervisor(system, request)

    supervisor.stop()

    with pytest.raises(RuntimeError):
        supervisor.start()


def test_supervisor_no_physical_operations(system, request):

    supervisor = start_supervisor(system, request)

    state = supervisor.status()

    assert state["physical_motion_enabled"] is False
    assert state["navigation_authorized"] is False

    assert not hasattr(supervisor, "arm")
    assert not hasattr(supervisor, "move")
    assert not hasattr(supervisor, "reset")

    system["motor"].move.assert_not_called()


def test_supervisor_mission_expiration(system, request):

    authorization = system["authorization"]

    authorization.mission_timeout_s = 0.1

    assert authorization.start(
        "test-mission",
        operator_confirmed=True,
        healthy=True,
        disarmed=True,
    )[0]

    supervisor = start_supervisor(system, request)

    assert wait_until(
        lambda: system["bridge"].fault_latched
    )

    assert supervisor.fault_reason == "MISSION_EXPIRED"

    assert authorization.terminal
    assert not authorization.completed

    system["motor"].move.assert_not_called()


def test_supervisor_thread_shutdown(system, request):

    supervisor = start_supervisor(system, request)

    supervisor.stop()

    assert supervisor.thread.is_alive() is False
    assert supervisor.status()["running"] is False
    assert system["authorization"].terminal


def test_supervisor_normal_completion(system, request):

    authorization = system["authorization"]

    assert authorization.start(
        "test-mission",
        operator_confirmed=True,
        healthy=True,
        disarmed=True,
    )[0]

    supervisor = start_supervisor(system, request)

    assert authorization.complete(
        "test-mission",
        healthy=True,
        disarmed=True,
        goal_verified=True,
    )[0]

    assert wait_until(
        lambda: not supervisor.status()["running"]
    )

    supervisor.stop()

    assert authorization.completed is True
    assert authorization.fault_reason is None
    assert supervisor.fault_reason is None
    assert system["bridge"].fault_latched is False
    assert supervisor.thread.is_alive() is False


def test_supervisor_pending_authorization_expires(
    system, request
):

    authorization = system["authorization"]

    assert authorization.start(
        "test-mission",
        operator_confirmed=True,
        healthy=True,
        disarmed=True,
    )[0]

    assert authorization.authorize(
        "test-mission",
        "cmd-1",
        "FORWARD",
        healthy=True,
        disarmed=True,
        perception_valid=True,
        ttl_s=0.1,
    )[0]

    supervisor = start_supervisor(system, request)

    assert wait_until(
        lambda: system["bridge"].fault_latched
    )

    assert (
        supervisor.fault_reason
        == "ACTION_AUTHORIZATION_EXPIRED"
    )

    assert authorization.terminal
    assert authorization.pending is None

    system["motor"].move.assert_not_called()


def test_supervisor_late_heartbeat_rejected(
    system, request
):

    supervisor = start_supervisor(
        system,
        request,
        heartbeat_timeout_s=0.1,
    )

    assert wait_until(
        lambda: system["bridge"].fault_latched
    )

    for _ in range(10):
        assert supervisor.heartbeat() is False

    assert supervisor.fault_reason == "COMMUNICATION_TIMEOUT"
    assert system["authorization"].terminal


def test_supervisor_invalid_clock(system):

    supervisor = AutonomousMissionSupervisor(
        system["guard"],
        clock=lambda: float("nan"),
    )

    with pytest.raises(RuntimeError, match="INVALID_CLOCK"):
        supervisor.start()

    assert supervisor.status()["running"] is False
    assert supervisor.thread is None

    system["motor"].move.assert_not_called()


def test_supervision_exception_revokes_mission(
    system, request, monkeypatch
):

    def broken_inspection():
        raise RuntimeError("SIMULATED_INSPECTION_FAILURE")

    monkeypatch.setattr(
        system["guard"],
        "inspect",
        broken_inspection,
    )

    supervisor = start_supervisor(system, request)

    assert wait_until(
        lambda: system["bridge"].fault_latched
    )

    assert supervisor.fault_reason == "SUPERVISION_EXCEPTION"
    assert system["authorization"].terminal

    system["motor"].move.assert_not_called()


def test_concurrent_heartbeats(system, request):

    supervisor = start_supervisor(system, request)

    with ThreadPoolExecutor(max_workers=4) as pool:

        results = list(
            pool.map(
                lambda _: supervisor.heartbeat(),
                range(32),
            )
        )

    assert all(results)
    assert supervisor.fault_reason is None
    assert supervisor.communication_valid() is True


def test_concurrent_heartbeats_after_revocation(
    system, request
):

    supervisor = start_supervisor(system, request)

    supervisor.fail("TEST_REVOCATION")

    with ThreadPoolExecutor(max_workers=4) as pool:

        results = list(
            pool.map(
                lambda _: supervisor.heartbeat(),
                range(32),
            )
        )

    assert not any(results)

    assert supervisor.fault_reason == "TEST_REVOCATION"
    assert system["authorization"].terminal
    assert system["bridge"].fault_latched

    system["motor"].move.assert_not_called()


def create_supervised_mission(system, request):

    supervisor = start_supervisor(system, request)

    coordinator = AutonomousMissionCoordinator(
        system["authorization"]
    )

    return SupervisedAutonomousMission(
        coordinator,
        supervisor,
    )


def begin_supervised_mission(mission):

    assert mission.authorize_local(
        "mission-1",
        operator_confirmed=True,
    )[0]

    assert mission.start_mission("mission-1")[0]


def supervised_action(mission, command_id="cmd-1"):

    return mission.request_action(
        "mission-1",
        command_id,
        "FORWARD",
        simulated_perception_valid=True,
    )


def test_supervised_complete_mission(system, request):

    mission = create_supervised_mission(system, request)

    begin_supervised_mission(mission)

    for index in range(3):

        cid = f"cmd-{index}"

        assert mission.heartbeat()
        assert supervised_action(mission, cid)[0]

        assert mission.verify_action(
            "mission-1",
            cid,
            simulated_stop_verified=True,
        )[0]

    assert mission.complete_mission(
        "mission-1",
        simulated_goal_verified=True,
    )[0]

    state = mission.status()

    assert state["coordinator"]["authorization"]["completed"]
    assert state["physical_commands_sent"] == 0
    assert state["physical_motion_enabled"] is False

    assert wait_until(
        lambda: not mission.supervisor.status()["running"]
    )

    system["motor"].move.assert_not_called()


def test_supervised_requires_local_authorization(
    system, request
):

    mission = create_supervised_mission(system, request)

    assert mission.start_mission("mission-1")[0] is False

    assert system["authorization"].terminal
    assert system["bridge"].fault_latched


def test_supervised_invalid_perception(system, request):

    mission = create_supervised_mission(system, request)

    begin_supervised_mission(mission)

    assert mission.request_action(
        "mission-1",
        "cmd-1",
        "FORWARD",
        simulated_perception_valid=False,
    )[0] is False

    assert system["authorization"].terminal
    assert system["bridge"].fault_latched


def test_supervised_executor_failure(system, request):

    mission = create_supervised_mission(system, request)

    begin_supervised_mission(mission)

    system["executor"].supervisor_fault()

    assert supervised_action(mission)[0] is False

    assert system["authorization"].terminal
    assert system["bridge"].fault_latched

    system["motor"].move.assert_not_called()


def test_supervised_disconnect(system, request):

    mission = create_supervised_mission(system, request)

    begin_supervised_mission(mission)

    assert mission.disconnect()[0] is False

    assert system["authorization"].terminal
    assert system["bridge"].fault_latched

    assert supervised_action(mission)[0] is False


def test_supervised_action_requires_verification(
    system, request
):

    mission = create_supervised_mission(system, request)

    begin_supervised_mission(mission)

    assert supervised_action(mission, "cmd-1")[0]

    assert supervised_action(
        mission, "cmd-2"
    )[0] is False

    assert system["bridge"].fault_latched


def test_supervised_no_physical_operations(
    system, request
):

    mission = create_supervised_mission(system, request)

    for name in ("arm", "move", "reset"):
        assert not hasattr(mission, name)

    state = mission.status()

    assert state["physical_motion_enabled"] is False
    assert state["navigation_authorized"] is False
    assert state["physical_commands_sent"] == 0

    system["motor"].move.assert_not_called()


def mission_message(
    protocol,
    command,
    command_id,
    payload=None,
):

    request = {
        "protocol_version": 1,
        "robot_id": "keyestudio",
        "command_id": command_id,
        "command": command,
        "payload": payload if payload is not None else {},
    }

    raw = (json.dumps(request) + "\n").encode()

    return protocol.process_message(raw)


def create_mission_protocol(system, request):

    mission = create_supervised_mission(
        system,
        request,
    )

    return AutonomousMissionProtocol(mission)


def test_mission_protocol_ping(system, request):

    protocol = create_mission_protocol(system, request)

    response = mission_message(protocol, "PING", "ping-1")

    assert response["status"] == "ACK"
    assert response["payload"]["response"] == "PONG"


def test_mission_protocol_status(system, request):

    protocol = create_mission_protocol(system, request)

    response = mission_message(protocol, "STATUS", "status-1")

    assert response["status"] == "ACK"
    assert response["payload"]["physical_motion_enabled"] is False
    assert response["payload"]["physical_commands_sent"] == 0


def test_mission_protocol_heartbeat(system, request):

    protocol = create_mission_protocol(system, request)

    response = mission_message(
        protocol, "HEARTBEAT", "heartbeat-1"
    )

    assert response["status"] == "ACK"


def test_mission_protocol_complete_sequence(system, request):

    protocol = create_mission_protocol(system, request)

    assert protocol.mission.authorize_local(
        "mission-1",
        operator_confirmed=True,
    )[0]

    commands = [
        (
            "MISSION_START",
            "start-1",
            {"mission_id": "mission-1"},
        ),
        (
            "MISSION_ACTION",
            "action-1",
            {
                "mission_id": "mission-1",
                "action": "FORWARD",
                "simulated_perception_valid": True,
            },
        ),
        (
            "MISSION_VERIFY",
            "verify-1",
            {
                "mission_id": "mission-1",
                "action_command_id": "action-1",
                "simulated_stop_verified": True,
            },
        ),
        (
            "MISSION_COMPLETE",
            "complete-1",
            {
                "mission_id": "mission-1",
                "simulated_goal_verified": True,
            },
        ),
    ]

    for command, command_id, payload in commands:

        response = mission_message(
            protocol,
            command,
            command_id,
            payload,
        )

        assert response["status"] == "ACK"
        assert response["payload"]["simulated"] is True

    assert system["authorization"].completed

    system["motor"].move.assert_not_called()


@pytest.mark.parametrize(
    "command",
    ["ARM", "MOVE", "DISARM", "RESET"],
)
def test_mission_protocol_physical_commands_blocked(
    system, request, command
):

    protocol = create_mission_protocol(system, request)

    response = mission_message(
        protocol,
        command,
        "forbidden-1",
    )

    assert response["status"] == "ERROR"

    assert system["authorization"].terminal
    assert system["bridge"].fault_latched

    system["motor"].move.assert_not_called()


def test_mission_protocol_remote_authorization_blocked(
    system, request
):

    protocol = create_mission_protocol(system, request)

    response = mission_message(
        protocol,
        "MISSION_START",
        "start-1",
        {
            "mission_id": "mission-1",
            "operator_confirmed": True,
        },
    )

    assert response["status"] == "ERROR"
    assert system["authorization"].terminal


def test_mission_protocol_start_without_authorization(
    system, request
):

    protocol = create_mission_protocol(system, request)

    response = mission_message(
        protocol,
        "MISSION_START",
        "start-1",
        {"mission_id": "mission-1"},
    )

    assert response["status"] == "ERROR"
    assert system["bridge"].fault_latched


def test_mission_protocol_duplicate_command(system, request):

    protocol = create_mission_protocol(system, request)

    first = mission_message(protocol, "PING", "ping-1")
    second = mission_message(protocol, "PING", "ping-1")

    assert first["status"] == "ACK"
    assert second["status"] == "ERROR"

    assert system["authorization"].terminal


def test_mission_protocol_duplicate_stop(system, request):

    protocol = create_mission_protocol(system, request)

    first = mission_message(protocol, "STOP", "stop-1")
    second = mission_message(protocol, "STOP", "stop-1")

    assert first["status"] == "ACK"
    assert second["status"] == "ACK"

    assert system["bridge"].fault_latched
    assert system["authorization"].terminal


def test_mission_protocol_disconnect(system, request):

    protocol = create_mission_protocol(system, request)

    protocol.invalidate_session()

    assert system["authorization"].terminal
    assert system["bridge"].fault_latched


@pytest.mark.parametrize(
    "raw",
    [
        b"invalid json",
        b"",
        b"\xff",
        b"{}",
        b"x" * 4097,
        b'{"command_id":"a","command_id":"b"}',
    ],
)
def test_mission_protocol_invalid_messages(
    system, request, raw
):

    protocol = create_mission_protocol(system, request)

    response = protocol.process_message(raw)

    assert response["status"] == "ERROR"
    assert system["authorization"].terminal
    assert system["bridge"].fault_latched

    system["motor"].move.assert_not_called()


@pytest.fixture
def mission_tcp(system, request):

    protocol = create_mission_protocol(
        system,
        request,
    )

    server = AutonomousMissionServer(protocol)

    errors = []

    def run_server():
        try:
            server.serve_forever()
        except Exception as exc:
            errors.append(exc)

    worker = threading.Thread(
        target=run_server,
        name="mission-tcp-test",
    )

    def cleanup():
        server.shutdown()
        worker.join(timeout=2.0)

        assert not worker.is_alive()
        assert not errors

    worker.start()

    request.addfinalizer(cleanup)

    assert server.wait_until_listening(2.0)

    return {
        "protocol": protocol,
        "server": server,
        "worker": worker,
        "address": server.bound_address,
    }


def tcp_frame(command, command_id, payload=None):

    message = {
        "protocol_version": 1,
        "robot_id": "keyestudio",
        "command_id": command_id,
        "command": command,
        "payload": (
            payload if payload is not None else {}
        ),
    }

    return (json.dumps(message) + "\n").encode()


def tcp_exchange(
    connection,
    stream,
    command,
    command_id,
    payload=None,
):

    connection.sendall(
        tcp_frame(command, command_id, payload)
    )

    raw = stream.readline()

    assert raw
    assert len(raw) <= 4096

    response = json.loads(raw)

    assert response["command_id"] == command_id
    assert response["protocol_version"] == 1
    assert response["robot_id"] == "keyestudio"

    return response


def test_mission_tcp_persistent_session(mission_tcp):

    with socket.create_connection(
        mission_tcp["address"],
        timeout=2.0,
    ) as conn:

        with conn.makefile("rb") as stream:

            for index in range(5):

                response = tcp_exchange(
                    conn,
                    stream,
                    "PING",
                    f"ping-{index}",
                )

                assert response["status"] == "ACK"
                assert response["payload"]["response"] == "PONG"

            response = tcp_exchange(
                conn,
                stream,
                "STATUS",
                "status-1",
            )

            assert response["status"] == "ACK"

            assert (
                response["payload"]["physical_motion_enabled"]
                is False
            )


def test_mission_tcp_heartbeat(mission_tcp):

    with socket.create_connection(
        mission_tcp["address"],
        timeout=2.0,
    ) as conn:

        with conn.makefile("rb") as stream:

            for index in range(5):

                response = tcp_exchange(
                    conn,
                    stream,
                    "HEARTBEAT",
                    f"heartbeat-{index}",
                )

                assert response["status"] == "ACK"

                time.sleep(0.05)


def test_mission_tcp_fragmented_message(mission_tcp):

    raw = tcp_frame("PING", "fragmented-1")

    with socket.create_connection(
        mission_tcp["address"],
        timeout=2.0,
    ) as conn:

        with conn.makefile("rb") as stream:

            conn.sendall(raw[:10])
            time.sleep(0.01)

            conn.sendall(raw[10:30])
            time.sleep(0.01)

            conn.sendall(raw[30:])

            response = json.loads(stream.readline())

            assert response["status"] == "ACK"

            assert (
                response["command_id"]
                == "fragmented-1"
            )


def test_mission_tcp_multiple_frames(mission_tcp):

    with socket.create_connection(
        mission_tcp["address"],
        timeout=2.0,
    ) as conn:

        with conn.makefile("rb") as stream:

            conn.sendall(
                tcp_frame("PING", "ping-1")
                + tcp_frame("PING", "ping-2")
            )

            first = json.loads(stream.readline())
            second = json.loads(stream.readline())

            assert first["status"] == "ACK"
            assert second["status"] == "ACK"

            assert first["command_id"] == "ping-1"
            assert second["command_id"] == "ping-2"


def test_mission_tcp_complete_sequence(
    mission_tcp, system
):

    protocol = mission_tcp["protocol"]

    assert protocol.mission.authorize_local(
        "mission-1",
        operator_confirmed=True,
    )[0]

    with socket.create_connection(
        mission_tcp["address"],
        timeout=2.0,
    ) as conn:

        with conn.makefile("rb") as stream:

            response = tcp_exchange(
                conn,
                stream,
                "MISSION_START",
                "start-1",
                {"mission_id": "mission-1"},
            )

            assert response["status"] == "ACK"

            for index, action_name in enumerate(
                ("FORWARD", "TURN_LEFT", "TURN_RIGHT")
            ):

                cid = f"action-{index}"

                response = tcp_exchange(
                    conn,
                    stream,
                    "HEARTBEAT",
                    f"heartbeat-{index}",
                )

                assert response["status"] == "ACK"

                response = tcp_exchange(
                    conn,
                    stream,
                    "MISSION_ACTION",
                    cid,
                    {
                        "mission_id": "mission-1",
                        "action": action_name,
                        "simulated_perception_valid": True,
                    },
                )

                assert response["status"] == "ACK"

                response = tcp_exchange(
                    conn,
                    stream,
                    "MISSION_VERIFY",
                    f"verify-{index}",
                    {
                        "mission_id": "mission-1",
                        "action_command_id": cid,
                        "simulated_stop_verified": True,
                    },
                )

                assert response["status"] == "ACK"

            response = tcp_exchange(
                conn,
                stream,
                "MISSION_COMPLETE",
                "complete-1",
                {
                    "mission_id": "mission-1",
                    "simulated_goal_verified": True,
                },
            )

            assert response["status"] == "ACK"

    mission_tcp["worker"].join(timeout=2.0)

    assert not mission_tcp["worker"].is_alive()

    state = system["authorization"].status()

    assert state["completed"] is True
    assert state["completed_pulses"] == 3
    assert state["fault_reason"] is None

    system["motor"].move.assert_not_called()


def test_mission_tcp_duplicate_revokes(
    mission_tcp, system
):

    with socket.create_connection(
        mission_tcp["address"],
        timeout=2.0,
    ) as conn:

        with conn.makefile("rb") as stream:

            first = tcp_exchange(
                conn, stream, "PING", "ping-1"
            )

            second = tcp_exchange(
                conn, stream, "PING", "ping-1"
            )

            assert first["status"] == "ACK"
            assert second["status"] == "ERROR"

            assert (
                second["payload"]["code"]
                == "DUPLICATE_COMMAND"
            )

            assert system["authorization"].terminal
            assert system["bridge"].fault_latched


def test_mission_tcp_disconnect_revokes(
    mission_tcp, system
):

    protocol = mission_tcp["protocol"]

    assert protocol.mission.authorize_local(
        "mission-1",
        operator_confirmed=True,
    )[0]

    with socket.create_connection(
        mission_tcp["address"],
        timeout=2.0,
    ) as conn:

        with conn.makefile("rb") as stream:

            response = tcp_exchange(
                conn,
                stream,
                "MISSION_START",
                "start-1",
                {"mission_id": "mission-1"},
            )

            assert response["status"] == "ACK"

    mission_tcp["worker"].join(timeout=2.0)

    assert not mission_tcp["worker"].is_alive()

    assert system["authorization"].terminal
    assert system["bridge"].fault_latched

    assert (
        system["authorization"].fault_reason
        == "COMMUNICATION_LOST"
    )

    system["motor"].move.assert_not_called()


def test_mission_tcp_heartbeat_timeout(
    mission_tcp, system
):

    with socket.create_connection(
        mission_tcp["address"],
        timeout=2.0,
    ) as conn:

        with conn.makefile("rb") as stream:

            response = tcp_exchange(
                conn,
                stream,
                "HEARTBEAT",
                "heartbeat-1",
            )

            assert response["status"] == "ACK"

            assert wait_until(
                lambda: system["bridge"].fault_latched
            )

            assert (
                system["authorization"].fault_reason
                == "COMMUNICATION_TIMEOUT"
            )

            system["motor"].move.assert_not_called()


def test_mission_tcp_external_binding_forbidden(
    system, request
):

    protocol = create_mission_protocol(
        system,
        request,
    )

    with pytest.raises(
        ValueError,
        match="LOOPBACK_REQUIRED",
    ):

        AutonomousMissionServer(
            protocol,
            host="0.0.0.0",
        )


def test_mission_tcp_duplicate_stop(
    mission_tcp, system
):

    with socket.create_connection(
        mission_tcp["address"],
        timeout=2.0,
    ) as conn:

        with conn.makefile("rb") as stream:

            first = tcp_exchange(
                conn, stream, "STOP", "stop-1"
            )

            second = tcp_exchange(
                conn, stream, "STOP", "stop-1"
            )

            assert first["status"] == "ACK"
            assert second["status"] == "ACK"

            assert system["authorization"].terminal
            assert system["bridge"].fault_latched

            system["motor"].move.assert_not_called()


def test_mission_tcp_oversized_frame(
    mission_tcp, system
):

    with socket.create_connection(
        mission_tcp["address"],
        timeout=2.0,
    ) as conn:

        conn.sendall(b"x" * 4097 + b"\n")

        mission_tcp["worker"].join(timeout=2.0)

        assert not mission_tcp["worker"].is_alive()

    assert system["authorization"].terminal
    assert system["bridge"].fault_latched

    system["motor"].move.assert_not_called()


def test_mission_tcp_reconnection_forbidden(
    mission_tcp, system
):

    with socket.create_connection(
        mission_tcp["address"],
        timeout=2.0,
    ) as conn:

        with conn.makefile("rb") as stream:

            response = tcp_exchange(
                conn, stream, "PING", "ping-1"
            )

            assert response["status"] == "ACK"

    mission_tcp["worker"].join(timeout=2.0)

    assert not mission_tcp["worker"].is_alive()

    with pytest.raises(OSError):

        with socket.create_connection(
            mission_tcp["address"],
            timeout=0.5,
        ):
            pass

    assert system["authorization"].terminal
    assert system["bridge"].fault_latched


def test_mission_tcp_invalid_json(
    mission_tcp, system
):

    with socket.create_connection(
        mission_tcp["address"],
        timeout=2.0,
    ) as conn:

        with conn.makefile("rb") as stream:

            conn.sendall(b"invalid json\n")

            response = json.loads(stream.readline())

            assert response["status"] == "ERROR"

    assert system["authorization"].terminal
    assert system["bridge"].fault_latched

    system["motor"].move.assert_not_called()


def test_mission_tcp_remote_authorization_forbidden(
    mission_tcp, system
):

    with socket.create_connection(
        mission_tcp["address"],
        timeout=2.0,
    ) as conn:

        with conn.makefile("rb") as stream:

            response = tcp_exchange(
                conn,
                stream,
                "MISSION_START",
                "start-1",
                {
                    "mission_id": "mission-1",
                    "operator_confirmed": True,
                },
            )

            assert response["status"] == "ERROR"

    assert system["authorization"].terminal
    assert system["bridge"].fault_latched


def test_mission_tcp_physical_move_forbidden(
    mission_tcp, system
):

    with socket.create_connection(
        mission_tcp["address"],
        timeout=2.0,
    ) as conn:

        with conn.makefile("rb") as stream:

            response = tcp_exchange(
                conn,
                stream,
                "MOVE",
                "move-1",
                {
                    "left": 30,
                    "right": 30,
                    "duration_ms": 100,
                },
            )

            assert response["status"] == "ERROR"

    assert system["authorization"].terminal
    assert system["bridge"].fault_latched

    system["motor"].move.assert_not_called()


def test_mission_tcp_shutdown_active_session(
    mission_tcp, system
):

    protocol = mission_tcp["protocol"]

    assert protocol.mission.authorize_local(
        "mission-1",
        operator_confirmed=True,
    )[0]

    with socket.create_connection(
        mission_tcp["address"],
        timeout=2.0,
    ) as conn:

        with conn.makefile("rb") as stream:

            response = tcp_exchange(
                conn,
                stream,
                "MISSION_START",
                "start-1",
                {"mission_id": "mission-1"},
            )

            assert response["status"] == "ACK"

            mission_tcp["server"].shutdown()

            mission_tcp["worker"].join(timeout=2.0)

            assert not mission_tcp["worker"].is_alive()

    assert system["authorization"].terminal
    assert system["bridge"].fault_latched

    system["motor"].move.assert_not_called()
