"""Bounded supervised cooperative physical integration."""

import argparse
import json
import time
import uuid
from contextlib import ExitStack
from datetime import datetime
from pathlib import Path

from src.execution.cooperative_transport_v421 import (
    CooperativeTransport,
)
from src.execution.thymio_cooperative_telemetry_v421 import (
    CooperativeTelemetryCapture,
)
from src.execution.thymio_physical import (
    ThymioPhysicalAdapter,
)
from src.navigation.physical_feedback_v421 import (
    PhysicalFeedback,
    verify_forward,
    verify_stationary,
)
from src.navigation.physical_trial_supervisor_v421 import (
    SEQUENCE,
    validate_forward,
)
from src.safety.sensor_freshness import boottime_ns
from src.safety.validators import SafetyValidator

ROOT = Path(__file__).resolve().parents[1]


def require(condition, reason):

    if not condition:
        raise RuntimeError(reason)


def load(path):

    return json.loads(
        (ROOT / path).read_text()
    )


def create_feedback():

    return PhysicalFeedback(
        ROOT / "runtime/robot_poses_operational_v421.json",
        SafetyValidator(
            load("config/safety/safety_v421_simulation.json"),
            load("config/planning/planner_v406.json"),
        ),
        max_sensor_age_ms=500,
    )


def fresh(feedback, cutoff, health=None):

    state = feedback.fresh(
        cutoff,
        on_wait=health,
    )

    sensor = state["sensor_timestamp_ns"]

    require(
        sensor > feedback.last_sensor_timestamp,
        "SENSOR_TIMESTAMP_REGRESSION",
    )

    feedback.last_sensor_timestamp = sensor

    return state


def stationary_pair(feedback, cutoff, health=None):

    first = fresh(
        feedback,
        cutoff,
        health,
    )

    second = fresh(
        feedback,
        first["sensor_timestamp_ns"] + 100_000_000,
        health,
    )

    verify_stationary(first, second)

    return second


def validate_both(state, targets):

    return {
        rid: validate_forward(
            state,
            rid,
            targets,
        )
        for rid in ("0", "1")
    }


def thymio_stopped(adapter, capture):

    status = adapter.status()

    require(
        status["connected"] is True
        and status["executor_loaded"] is True
        and status["stopped"] is True,
        "THYMIO_STOP_NOT_CONFIRMED",
    )

    capture.confirm_stationary(
        time.monotonic_ns(),
        adapter.status,
    )

    return boottime_ns()


def execute_thymio(
    adapter,
    capture,
    transport,
    before,
):

    transport.check_health()

    remaining_ns = (
        before["sensor_timestamp_ns"]
        + 500_000_000
        - boottime_ns()
    )

    require(
        remaining_ns > 0,
        "STALE_THYMIO_AUTHORIZATION",
    )

    deadline = (
        time.monotonic()
        + remaining_ns / 1e9
    )

    movement = adapter.controller.impulso(
        100,
        100,
        0.5,
        deadline=deadline,
    )

    require(
        movement["ack_received"] is True
        and movement["done_received"] is True,
        "THYMIO_EXECUTION_UNCONFIRMED",
    )

    done = capture.find_done(
        movement["sequence"]
    )

    stop_ns = thymio_stopped(
        adapter,
        capture,
    )

    transport.check_health()

    return {
        "movement": movement,
        "done_event": done,
        "stop_ns": stop_ns,
    }


def execute_keyestudio(
    transport,
    grant,
    before,
):

    command_id = uuid.uuid4().hex

    result = transport.send(
        "ACTION",
        nonce=grant["nonce"],
        command_id=command_id,
        action="FORWARD",
        visual_session=before["session"],
        frame_id=before["frame_id"],
        perception_valid=True,
    )

    require(
        result["simulated"] is False
        and result["software_stopped"] is True
        and result["disarmed"] is True
        and result["command_id"] == command_id
        and result["activation"]["activation_valid"] is True,
        "KEYESTUDIO_EXECUTION_UNCONFIRMED",
    )

    return {
        "command_id": command_id,
        "response": result,
        "stop_ns": boottime_ns(),
    }


def run_trial(feedback, targets, report):

    transport = CooperativeTransport()

    adapter = ThymioPhysicalAdapter()

    capture = CooperativeTelemetryCapture()

    with ExitStack() as cleanup:

        cleanup.callback(capture.close)
        capture.install()

        cleanup.callback(adapter.close)

        initial = adapter.connect()

        require(
            initial["stopped"] is True
            and initial["executor_loaded"] is True,
            "THYMIO_INITIAL_STATE_INVALID",
        )

        thymio_stopped(adapter, capture)

        cleanup.callback(transport.close)
        transport.connect()

        for index, rid in enumerate(SEQUENCE, 1):

            print(
                "\nACTION:", index,
                "| ROBOT:", rid,
                "| FORWARD",
                flush=True,
            )

            transport.check_health()

            thymio_stopped(adapter, capture)

            stationary_pair(
                feedback,
                boottime_ns(),
                transport.check_health,
            )

            grant = None

            if rid == "1":

                grant = transport.send("CHALLENGE")

                require(
                    grant["ttl_ms"] == 500,
                    "INVALID_AUTHORIZATION_TTL",
                )

            before = fresh(
                feedback,
                boottime_ns(),
                transport.check_health,
            )

            safety = validate_both(
                before,
                targets,
            )

            require(
                adapter.status()["stopped"] is True,
                "THYMIO_NOT_STATIONARY",
            )

            record = {
                "index": index,
                "robot_id": rid,
                "action": "FORWARD",
                "before": before,
                "safety": safety,
                "result": "PENDING",
            }

            report["actions"].append(record)

            report["physical_move_attempts"][rid] += 1

            if rid == "0":

                execution = execute_thymio(
                    adapter,
                    capture,
                    transport,
                    before,
                )

            else:

                execution = execute_keyestudio(
                    transport,
                    grant,
                    before,
                )

            record["execution"] = execution

            after = stationary_pair(
                feedback,
                execution["stop_ns"],
                transport.check_health,
            )

            metrics = verify_forward(
                before,
                after,
                rid,
            )

            record["after"] = after
            record["motion_metrics"] = metrics

            if rid == "1":

                verified = transport.send(
                    "VERIFY",
                    command_id=execution["command_id"],
                    visual_session=after["session"],
                    frame_id=after["frame_id"],
                    visual_stop_verified=True,
                )

                require(
                    verified["completed_pulses"]
                    == report["physical_move_attempts"]["1"],
                    "REMOTE_COMPLETION_MISMATCH",
                )

            thymio_stopped(adapter, capture)

            transport.check_health()

            record["result"] = "PASS"

            print(
                json.dumps(metrics, indent=2),
                flush=True,
            )

            print("ACTION RESULT: PASS")

        final = transport.send("COMPLETE")

        require(
            final["trial_completed"] is True
            and final["completed_pulses"] == 3
            and final["physical_move_attempts"] == 3
            and final["mission_goal_verified"] is False,
            "REMOTE_TRIAL_INCOMPLETE",
        )

        report["remote_final"] = final


def main():

    parser = argparse.ArgumentParser()

    parser.add_argument(
        "--execute",
        action="store_true",
    )

    args = parser.parse_args()

    mission = load(
        "evidencias/missoes/"
        "V421_COOPERATIVE_OPERATIONAL_20261209_153603_522361.json"
    )

    targets = mission["targets"]

    feedback = create_feedback()

    report = {
        "version": "V421.0.3-experimental",
        "experiment": "COOPERATIVE_PHYSICAL_TRIAL",
        "sequence": list(SEQUENCE),
        "physical_move_attempts": {
            "0": 0,
            "1": 0,
        },
        "actions": [],
        "navigation_authorized": False,
        "mission_goal_verified": False,
        "result": "FAIL",
    }

    try:

        if not args.execute:

            state = stationary_pair(
                feedback,
                boottime_ns(),
            )

            result = validate_both(
                state,
                targets,
            )

            print(json.dumps(result, indent=2))

            print("COORDINATOR PREFLIGHT: PASS")
            print("PHYSICAL MOVE ATTEMPTS: 0")

            return 0

        print("SUPERVISED SIX-PULSE TRIAL")
        print("AUTONOMOUS MISSION NOT AUTHORIZED")

        print(
            "Both robots must be stationary; "
            "all corridors clear and physically contained."
        )

        print(
            "Operator must have immediate access "
            "to both motor power cutoffs."
        )

        confirmation = input(
            "Type SIX SUPERVISED COOPERATIVE PULSES: "
        )

        require(
            confirmation
            == "SIX SUPERVISED COOPERATIVE PULSES",
            "OPERATOR_AUTHORIZATION_DENIED",
        )

        run_trial(
            feedback,
            targets,
            report,
        )

        require(
            len(report["actions"]) == 6
            and all(
                action["result"] == "PASS"
                for action in report["actions"]
            ),
            "COOPERATIVE_TRIAL_INCOMPLETE",
        )

        report["result"] = "PASS"

    except BaseException as error:  # noqa: BLE001

        report["error"] = str(error)

        print("TRIAL ABORTED:", error)
        print("DO NOT RETRY AUTOMATICALLY")
        print("VERIFY PHYSICAL MOTOR POWER IS OFF")

    finally:

        if args.execute:

            stamp = datetime.now().strftime(
                "%Y%m%d_%H%M%S_%f"
            )

            output = (
                ROOT
                / "evidencias/seguranca/metricas"
                / f"V421_COOPERATIVE_PHYSICAL_{stamp}.json"
            )

            output.parent.mkdir(
                parents=True,
                exist_ok=True,
            )

            output.write_text(
                json.dumps(
                    report,
                    indent=2,
                    allow_nan=False,
                )
                + "\n"
            )

            print("RESULT:", report["result"])
            print(
                "PHYSICAL MOVE ATTEMPTS:",
                report["physical_move_attempts"],
            )
            print("REPORT:", output)

    return 0 if report["result"] == "PASS" else 1


if __name__ == "__main__":

    raise SystemExit(main())
