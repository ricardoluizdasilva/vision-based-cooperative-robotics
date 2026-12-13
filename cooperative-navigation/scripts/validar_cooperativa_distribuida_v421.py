"""EXP60C live robot perception and simulated execution.

Virtual objects. No physical or network actuator access.
"""

import argparse
import json
import signal
import subprocess
import time
from dataclasses import asdict
from datetime import datetime
from pathlib import Path

from src.execution.autonomous_mission_client import (
    AutonomousMissionClient,
)
from src.execution.autonomous_mission_heartbeat import (
    AutonomousMissionHeartbeat,
)
from src.execution.cooperative_execution_v421 import (
    CooperativeExecution,
)
from src.execution.live_temporal_codec import LiveTemporalCodec
from src.execution.live_temporal_runner import LiveTemporalRunner
from src.execution.live_temporal_session import LiveTemporalSession
from src.navigation.cooperative_planner_v421 import (
    CooperativePlanner,
)
from src.navigation.cooperative_temporal_feedback_v421 import (
    CooperativeTemporalFeedback,
)
from src.navigation.experimental_motion_model import (
    ExperimentalMotionModel,
)
from src.navigation.incremental_controller import (
    Action,
    IncrementalController,
    Pose,
)
from src.safety.sensor_freshness import boottime_ns
from src.safety.supervisor import CentralSafetySupervisor
from src.safety.validators import SafetyValidator

ROOT = Path(__file__).resolve().parents[1]

STATE = ROOT / "runtime/robot_poses_exp60c.json"

TTL_NS = 500_000_000


def load(path):
    return json.loads((ROOT / path).read_text())


def require(condition, reason):
    if not condition:
        raise RuntimeError(reason)


def sensor_age_ms(state):

    timestamp = state.get("sensor_timestamp_ns")

    require(
        type(timestamp) is int and timestamp > 0,
        "INVALID_SENSOR_TIMESTAMP",
    )

    age = boottime_ns() - timestamp

    require(
        0 <= age < TTL_NS,
        "SENSOR_FRAME_STALE_OR_FUTURE",
    )

    return age / 1e6


def read_state(validator):

    state = load(STATE)

    require(
        state.get("version") == "V421.0-exp60c",
        "UNEXPECTED_LOCALIZATION_VERSION",
    )

    require(
        state.get("simulation_only") is True
        and state.get("navigation_authorized") is False
        and state.get("physical_position_validated") is False,
        "UNEXPECTED_AUTHORIZATION_STATE",
    )

    require(
        state.get("fixed_references") == [10, 11, 12, 13],
        "FOUR_REFERENCES_REQUIRED",
    )

    valid, reason = validator.validate_perception(
        state, time.monotonic_ns()
    )

    require(valid, reason)

    sensor_age_ms(state)

    return state


def wait_fresh(
    validator,
    cutoff_ns,
    session=None,
    minimum_frame=0,
    timeout_s=5.0,
):

    deadline = time.monotonic() + timeout_s

    last_error = "NO_OBSERVATION"

    while time.monotonic() < deadline:

        try:

            state = read_state(validator)

            if session is not None:

                require(
                    state["session"] == session,
                    "SESSION_CHANGED",
                )

            if (
                state["sensor_timestamp_ns"] > cutoff_ns
                and state["frame_id"] > minimum_frame
            ):
                return state

        except (
            OSError,
            ValueError,
            RuntimeError,
        ) as error:

            last_error = str(error)

            if session is not None:
                raise

        time.sleep(0.02)

    raise RuntimeError(
        f"FRESH_OBSERVATION_TIMEOUT: {last_error}"
    )


def poses_from(state):

    return {
        rid: Pose(
            item["x_cm"],
            item["y_cm"],
            item["robot_heading_deg"],
        )
        for rid, item in state["robots"].items()
    }


def main():

    parser = argparse.ArgumentParser()

    parser.add_argument(
        "--mission-id",
        required=True,
    )

    parser.add_argument(
        "--port",
        type=int,
        default=18769,
    )

    args = parser.parse_args()


    safety = load(
        "config/safety/safety_v421_simulation.json"
    )

    planner_config = load(
        "config/planning/planner_v406.json"
    )

    require(
        safety["mode"] == "SIMULATION_ONLY"
        and safety["physical_motion_enabled"] is False
        and safety["navigation_authorized"] is False,
        "PHYSICAL_OPERATION_FORBIDDEN",
    )

    validator = SafetyValidator(
        safety, planner_config
    )

    supervisor = CentralSafetySupervisor(
        validator
    )

    execution = CooperativeExecution(
        supervisor=supervisor,
        clock=time.monotonic_ns,
    )

    models = {
        "0": ExperimentalMotionModel(
            ROOT / "config/robots/"
            "motion_model_thymio_v409.json"
        ),
        "1": ExperimentalMotionModel(
            ROOT / "config/robots/"
            "motion_model_keyestudio_v407.json"
        ),
    }

    controllers = {
        rid: IncrementalController(
            model.profile(),
            goal_tolerance_cm=2.0,
            heading_tolerance_deg=5.0,
        )
        for rid, model in models.items()
    }

    objects = [
        {
            "name": "cup",
            "center_cm": (25.0, 110.0),
            "radius_cm": 8.75,
        },
        {
            "name": "bottle",
            "center_cm": (75.0, 110.0),
            "radius_cm": 5.5,
        },
    ]

    planner = CooperativePlanner(
        objects=objects,
        targets={
            "0": objects[0],
            "1": objects[1],
        },
        models=models,
        controllers=controllers,
        goals={
            "0": (28.0, 85.0),
            "1": (72.0, 80.0),
        },
        radii=validator.radii,
        uncertainty=3.0,
        goal_changes=[],
        dynamic=True,
    )

    stamp = datetime.now().strftime(
        "%Y%m%d_%H%M%S_%f"
    )

    output = (
        ROOT / "evidencias/seguranca/metricas"
        / f"V421_EXP60D_DISTRIBUTED_{stamp}.json"
    )

    camera_log = (
        ROOT / "evidencias/logs"
        / f"V421_EXP60D_CAMERA_{stamp}.log"
    )

    camera_log.parent.mkdir(
        parents=True, exist_ok=True
    )

    report = {
        "version": "V421.0-experimental",
        "experiment": "EXP60D_DISTRIBUTED_COOPERATIVE",
        "mission_id": args.mission_id,
        "distributed_simulation": True,
        "remote_robot_id": "1",
        "remote_action_verified": False,
        "remote_session_closed": False,
        "simulation_only": True,
        "real_robot_perception": True,
        "virtual_objects": True,
        "objects": objects,
        "geometry_validated": False,
        "mechanical_stop_verified": False,
        "physical_motion_enabled": False,
        "physical_commands_sent": 0,
        "navigation_authorized": False,
        "goal_completion_claimed": False,
        "actions": [],
        "result": "FAIL",
    }

    producer = None
    remote_session = None
    remote_client = None
    remote_reserved = False

    try:

        with camera_log.open("x") as stream:

            start_cutoff = boottime_ns()

            producer = subprocess.Popen(
                [
                    "/usr/bin/python3", "-u",
                    "scripts/localizacao_cinematica_exp60c_v421.py",
                    "--frames", "600",
                ],
                cwd=ROOT,
                stdout=stream,
                stderr=subprocess.STDOUT,
            )

        print("CAMERA PRODUCER STARTED")

        state = wait_fresh(
            validator,
            cutoff_ns=start_cutoff,
            timeout_s=30.0,
        )

        session = state["session"]

        print("VISUAL SESSION:", session)
        print("INITIAL POSES:")
        print(json.dumps(state["robots"], indent=2))

        require(
            execution.initialize(state),
            "EXECUTION_INITIALIZATION_FAILED",
        )

        print("INITIALIZATION: PASS")

        cutoff = boottime_ns()

        for rid in ("0",):

            state = wait_fresh(
                validator,
                cutoff_ns=cutoff,
                session=session,
                minimum_frame=state["frame_id"],
            )

            poses = poses_from(state)

            action, path, predicted = planner.decide(
                rid, poses, state["frame_id"]
            )

            require(
                action in (
                    Action.FORWARD,
                    Action.TURN_LEFT,
                    Action.TURN_RIGHT,
                ),
                "NO_MOTION_ACTION_FOR_TEST",
            )

            duration = models[rid].profile().duration_ms

            age = sensor_age_ms(state)

            require(
                execution.request(
                    rid=rid,
                    action=action,
                    predicted=predicted,
                    duration_ms=duration,
                    perception=state,
                    obstacles=objects,
                ),
                "SIMULATED_ACTION_REJECTED",
            )

            item = {
                "robot_id": rid,
                "visual_session": session,
                "frame_id": state["frame_id"],
                "sensor_age_at_dispatch_ms": age,
                "observed_pose": asdict(poses[rid]),
                "predicted_pose": asdict(predicted),
                "action": action.value,
                "planned_path_cm": path,
                "duration_ms": duration,
                "simulated_command_accepted": True,
                "simulated_stop_confirmed": False,
                "physical_motion_verified": False,
            }

            report["actions"].append(item)

            print("\nROBOT:", rid)
            print("FRAME:", state["frame_id"])
            print("ACTION:", action.value)
            print("SENSOR AGE MS:", round(age, 3))
            print("SIMULATED ACTION ACCEPTED")

            deadline = time.monotonic() + 2.0

            while execution.coordinator.active_robot is not None:

                require(
                    time.monotonic() < deadline,
                    "EXECUTION_TIMEOUT",
                )

                state = read_state(validator)

                require(
                    state["session"] == session,
                    "PERCEPTION_SESSION_CHANGED",
                )

                require(
                    execution.tick(state),
                    "EXECUTION_MONITORING_FAILED",
                )

                statuses = execution.statuses()

                moving = [
                    robot_id
                    for robot_id, status in statuses.items()
                    if status.state == "MOVING"
                ]

                require(
                    moving in ([], [rid]),
                    "UNEXPECTED_CONCURRENT_MOVEMENT",
                )

                time.sleep(0.02)

            require(
                supervisor.state.value == "READY",
                "SUPERVISOR_NOT_READY",
            )

            require(
                all(
                    status.stopped
                    and not status.stop_pending
                    for status in execution.statuses().values()
                ),
                "STOP_NOT_CONFIRMED",
            )

            item["simulated_stop_confirmed"] = True

            cutoff = boottime_ns()

            print("SIMULATED STOP CONFIRMED")

            # No predicted pose is injected into the
            # camera state. The robots remain stationary.

        # Reserve the distributed phase exclusively.
        # No additional local motion requests are issued.

        require(
            execution.coordinator.active_robot is None,
            "LOCAL_MOVEMENT_STILL_ACTIVE",
        )

        require(
            all(
                status.stopped
                and status.state == "READY"
                for status in execution.statuses().values()
            ),
            "LOCAL_EXECUTORS_NOT_STOPPED",
        )

        remote_reserved = True

        remote_client = AutonomousMissionClient(
            host="127.0.0.1",
            port=args.port,
            timeout_s=0.2,
        )

        remote_client.codec = LiveTemporalCodec()

        heartbeat = AutonomousMissionHeartbeat(
            remote_client,
            interval_s=0.2,
        )

        remote_session = LiveTemporalSession(
            remote_client,
            heartbeat,
        )

        def read_remote_state():

            require(
                remote_reserved,
                "REMOTE_RESERVATION_REQUIRED",
            )

            require(
                execution.coordinator.active_robot is None,
                "LOCAL_MOVEMENT_FORBIDDEN",
            )

            return read_state(validator)

        feedback = CooperativeTemporalFeedback(
            planner=planner,
            validator=validator,
            state_reader=read_remote_state,
            visual_session=session,
            minimum_frame=state["frame_id"],
            local_execution=execution,
        )

        runner = LiveTemporalRunner(
            remote_session,
            feedback,
        )

        print("\\n========== DISTRIBUTED PHASE ==========")
        print("REMOTE ROBOT: KEYESTUDIO")
        print("LOCAL MOTION RESERVED: False")
        print("TEMPORAL TTL: 500 ms")

        remote_result = runner.run(
            mission_id=args.mission_id,
        )

        report["remote_result"] = remote_result

        require(
            remote_result["result"] == "PASS",
            "REMOTE_ACTION_FAILED",
        )

        require(
            remote_result["physical_commands_sent"] == 0
            and remote_result["physical_motion_enabled"] is False
            and remote_result["navigation_authorized"] is False,
            "UNEXPECTED_REMOTE_PHYSICAL_AUTHORIZATION",
        )

        require(
            remote_result["post_challenge_observation"] is True
            and remote_result["simulated_action_verified"] is True,
            "REMOTE_VERIFICATION_FAILED",
        )

        require(
            remote_result["challenge_to_action_ack_ms"] < 500,
            "REMOTE_TEMPORAL_BUDGET_EXPIRED",
        )

        require(
            remote_session.completed_actions == 1
            and not remote_client.connected,
            "REMOTE_SESSION_NOT_CLOSED",
        )

        report["remote_action_verified"] = True
        report["remote_session_closed"] = True

        remote_reserved = False

        print("REMOTE ACTION VERIFIED: PASS")
        print("REMOTE SESSION CLOSED: PASS")

        # The local coordinator remains simulation only.
        # Remote verification is not a mechanical stop.

        require(
            execution.tick(read_state(validator)),
            "FINAL_LOCAL_MONITORING_FAILED",
        )

        require(
            execution.complete(),
            "SIMULATED_COMPLETION_FAILED",
        )

        statuses = execution.statuses()

        require(
            supervisor.state.value == "COMPLETED"
            and all(
                status.state == "DISARMED"
                and status.stopped
                and status.simulated
                and not status.physical_motion_authorized
                for status in statuses.values()
            ),
            "INVALID_FINAL_STATE",
        )

        events = execution.coordinator.events

        accepted = sum(
            event["event"] == "SIMULATED_COMMAND_ACCEPTED"
            for event in events
        )

        confirmed = sum(
            event["event"] == "SIMULATED_STOP_CONFIRMED"
            for event in events
        )

        require(
            accepted == confirmed == 1,
            "EVENT_COUNT_MISMATCH",
        )

        report["local_accepted_commands"] = accepted
        report["remote_accepted_commands"] = 1
        report["accepted_commands"] = accepted + 1
        report["local_confirmed_stops"] = confirmed
        report["remote_verified_actions"] = 1
        report["confirmed_stops"] = confirmed + 1
        report["result"] = "PASS"

    # Experimental safety boundary: stop both executors
    # and preserve evidence on unexpected failures.
    except BaseException as error:  # noqa: BLE001

        report["error"] = str(error)
        report["error_type"] = type(error).__name__

        execution.emergency_stop(
            "LIVE_INTEGRATION_FAILED"
        )

        print("EXPERIMENT FAILED:", repr(error))

    finally:

        report["supervisor_state"] = supervisor.state.value

        report["fault_reason"] = supervisor.fault_reason

        report["final_executor_statuses"] = {
            rid: asdict(status)
            for rid, status in execution.statuses().items()
        }

        report["execution_events"] = list(
            execution.coordinator.events
        )

        report["camera_log"] = str(camera_log)

        if remote_session is not None:
            remote_session.close()

        execution.close()

        if producer is not None:

            if producer.poll() is None:

                producer.send_signal(signal.SIGINT)

                try:
                    producer.wait(timeout=10)

                except subprocess.TimeoutExpired:

                    producer.kill()
                    producer.wait()

            report["camera_process_exit_code"] = (
                producer.returncode
            )

        with output.open("x") as stream:

            json.dump(
                report,
                stream,
                indent=2,
                allow_nan=False,
            )

            stream.write("\n")

        print("\n========== FINAL SUMMARY ==========")

        print(json.dumps({
            key: value
            for key, value in report.items()
            if key != "execution_events"
        }, indent=2))

        print("REPORT:", output)
        print("CAMERA LOG:", camera_log)
        print("PHYSICAL COMMANDS SENT: 0")
        print("NAVIGATION AUTHORIZED: FALSE")
        print("STEP 322.4:", report["result"])

    return 0 if report["result"] == "PASS" else 1


if __name__ == "__main__":
    raise SystemExit(main())
