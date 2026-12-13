"""Experimental supervised goal-directed cooperative mission."""

import argparse
import json
import time
from contextlib import ExitStack
from datetime import datetime

from scripts.run_cooperative_physical_trial_v421 import (
    ROOT,
    create_feedback,
    execute_keyestudio,
    execute_thymio,
    fresh,
    load,
    require,
    stationary_pair,
    thymio_stopped,
)
from src.execution.cooperative_mission_transport_v421 import (
    CooperativeTransport,
)
from src.execution.thymio_cooperative_telemetry_v421 import (
    CooperativeTelemetryCapture,
)
from src.execution.thymio_physical import (
    ThymioPhysicalAdapter,
)
from src.navigation.physical_feedback_v421 import (
    verify_forward,
    verify_stationary,
)
from src.navigation.physical_mission_planner_v421 import (
    GOAL_TOLERANCE_CM,
    GOALS,
    MAXIMUM_PULSES,
    create_planner,
    decide_next,
    remaining_distance,
    validate_envelope,
)
from src.safety.sensor_freshness import boottime_ns


def check_scene(state, targets):

    for rid in ("0", "1"):

        validate_envelope(
            state,
            rid,
            targets,
        )

        robot = state["robots"][rid]

        require(
            20 <= robot["y_cm"] <= GOALS[rid][1],
            f"OUTSIDE_MISSION_CORRIDOR:{rid}",
        )

        if rid == "0":

            require(
                20 <= robot["x_cm"] <= 30,
                "THYMIO_CORRIDOR_VIOLATION",
            )

        else:

            require(
                70 <= robot["x_cm"] <= 73.285,
                "KEYESTUDIO_CORRIDOR_VIOLATION",
            )


KEYESTUDIO_SETTLING_NS = 500_000_000


def wait_keyestudio_settling(
    transport,
    stop_ns,
):

    cutoff = stop_ns + KEYESTUDIO_SETTLING_NS

    while boottime_ns() < cutoff:

        transport.check_health()

        remote_stopped(transport)

        time.sleep(0.02)

    remote_stopped(transport)

    return cutoff


def remote_stopped(transport):

    result = transport.send("HEARTBEAT")

    require(
        result["healthy"] is True
        and result["disarmed"] is True
        and result["software_stopped"] is True,
        "REMOTE_STOP_UNCONFIRMED",
    )


def run_mission(feedback, planner, targets, report):

    transport = CooperativeTransport()

    adapter = ThymioPhysicalAdapter()

    capture = CooperativeTelemetryCapture()

    counts = report["physical_move_attempts"]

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

        deadline = time.monotonic() + 175

        while True:

            require(
                time.monotonic() < deadline,
                "MISSION_TIMEOUT",
            )

            progress = False

            for rid in ("0", "1"):

                require(
                    time.monotonic() < deadline,
                    "MISSION_TIMEOUT",
                )

                transport.check_health()

                remote_stopped(transport)

                thymio_stopped(adapter, capture)

                stationary = stationary_pair(
                    feedback,
                    boottime_ns(),
                    transport.check_health,
                )

                check_scene(stationary, targets)

                decision = decide_next(
                    planner,
                    stationary,
                    rid,
                )

                if decision["goal_reached"]:

                    print(
                        "GOAL REACHED:", rid,
                        "| DISTANCE:",
                        round(
                            decision["remaining_distance_cm"],
                            3,
                        ),
                        flush=True,
                    )

                    continue

                require(
                    counts[rid] < MAXIMUM_PULSES[rid],
                    f"PULSE_LIMIT:{rid}",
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

                verify_stationary(
                    stationary,
                    before,
                )

                check_scene(before, targets)

                decision = decide_next(
                    planner,
                    before,
                    rid,
                )

                require(
                    decision["action"] == "FORWARD",
                    "ACTION_CHANGED_OR_GOAL_REACHED",
                )

                require(
                    adapter.status()["stopped"] is True,
                    "THYMIO_STOP_UNCONFIRMED",
                )

                record = {
                    "index": len(report["actions"]) + 1,
                    "robot_id": rid,
                    "before": before,
                    "decision": decision,
                    "result": "PENDING",
                }

                report["actions"].append(record)

                counts[rid] += 1

                print(
                    "\nACTION:", record["index"],
                    "| ROBOT:", rid,
                    "| FORWARD",
                    "| REMAINING:",
                    round(
                        decision["remaining_distance_cm"],
                        3,
                    ),
                    "cm",
                    flush=True,
                )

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

                cutoff = execution["stop_ns"]

                if rid == "1":

                    cutoff = wait_keyestudio_settling(
                        transport,
                        cutoff,
                    )

                record["visual_cutoff_ns"] = cutoff

                after = stationary_pair(
                    feedback,
                    cutoff,
                    transport.check_health,
                )

                metrics = verify_forward(
                    before,
                    after,
                    rid,
                )

                check_scene(after, targets)

                previous_distance = remaining_distance(
                    before, rid
                )

                current_distance = remaining_distance(
                    after, rid
                )

                require(
                    previous_distance - current_distance >= 0.2
                    or current_distance <= GOAL_TOLERANCE_CM,
                    "INSUFFICIENT_OBSERVED_PROGRESS",
                )

                record["after"] = after
                record["motion_metrics"] = metrics

                record["remaining_distance_cm"] = (
                    current_distance
                )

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
                        == counts["1"],
                        "REMOTE_COMPLETION_MISMATCH",
                    )

                thymio_stopped(adapter, capture)

                remote_stopped(transport)

                transport.check_health()

                record["result"] = "PASS"

                progress = True

                print(
                    "ACTION RESULT: PASS",
                    "| ADVANCE:",
                    round(metrics["longitudinal_cm"], 3),
                    "cm",
                    "| REMAINING:",
                    round(current_distance, 3),
                    "cm",
                    flush=True,
                )

            final = stationary_pair(
                feedback,
                boottime_ns(),
                transport.check_health,
            )

            check_scene(final, targets)

            distances = {
                rid: remaining_distance(final, rid)
                for rid in ("0", "1")
            }

            report["remaining_distances_cm"] = distances

            if all(
                value <= GOAL_TOLERANCE_CM
                for value in distances.values()
            ):

                thymio_stopped(adapter, capture)

                remote_stopped(transport)

                remote_final = transport.send("COMPLETE")

                require(
                    remote_final["trial_completed"] is True
                    and remote_final["completed_pulses"]
                    == counts["1"]
                    and remote_final["physical_move_attempts"]
                    == counts["1"],
                    "REMOTE_MISSION_INCOMPLETE",
                )

                report["remote_final"] = remote_final
                report["final_observation"] = final
                report["estimated_goals_reached"] = True

                break

            require(
                progress,
                "MISSION_NO_PROGRESS",
            )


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

    planner = create_planner(targets)

    feedback = create_feedback()

    report = {
        "version": "V421.0.4-experimental",
        "experiment": "COOPERATIVE_GOAL_DIRECTED_MISSION",
        "goals": GOALS,
        "targets": targets,
        "goal_tolerance_cm": GOAL_TOLERANCE_CM,
        "maximum_pulses": MAXIMUM_PULSES,
        "physical_move_attempts": {
            "0": 0,
            "1": 0,
        },
        "actions": [],
        "navigation_authorized": False,
        "estimated_goals_reached": False,
        "independent_physical_goal_validation": False,
        "result": "FAIL",
    }

    try:

        if not args.execute:

            state = stationary_pair(
                feedback,
                boottime_ns(),
            )

            check_scene(state, targets)

            for rid in ("0", "1"):

                print(
                    json.dumps(
                        decide_next(planner, state, rid),
                        indent=2,
                    )
                )

            print("MISSION PREFLIGHT: PASS")
            print("PHYSICAL MOVE ATTEMPTS: 0")

            return 0

        print("EXPERIMENTAL SUPERVISED MISSION")
        print("FORWARD ONLY")
        print("MAXIMUM PULSES PER ROBOT: 25")
        print("OPERATOR AND PHYSICAL POWER CUTOFF REQUIRED")
        print("STATIC SCENE AND PHYSICAL CONTAINMENT REQUIRED")

        confirmation = input(
            "Type SUPERVISED COOPERATIVE MISSION: "
        )

        require(
            confirmation == "SUPERVISED COOPERATIVE MISSION",
            "OPERATOR_AUTHORIZATION_DENIED",
        )

        run_mission(
            feedback,
            planner,
            targets,
            report,
        )

        require(
            report["estimated_goals_reached"] is True,
            "GOALS_NOT_REACHED",
        )

        report["result"] = "PASS"

    except BaseException as error:  # noqa: BLE001

        report["error"] = str(error)

        print("MISSION ABORTED:", error)
        print("DO NOT RETRY AUTOMATICALLY")
        print("VERIFY PHYSICAL MOTOR POWER IS OFF")

    finally:

        if args.execute:

            stamp = datetime.now().strftime(
                "%Y%m%d_%H%M%S_%f"
            )

            output = (
                ROOT
                / "evidencias/missoes"
                / f"V421_PHYSICAL_MISSION_{stamp}.json"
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
                "ESTIMATED GOALS REACHED:",
                report["estimated_goals_reached"],
            )

            print(
                "PHYSICAL MOVE ATTEMPTS:",
                report["physical_move_attempts"],
            )

            print("REPORT:", output)

    return 0 if report["result"] == "PASS" else 1


if __name__ == "__main__":

    raise SystemExit(main())
