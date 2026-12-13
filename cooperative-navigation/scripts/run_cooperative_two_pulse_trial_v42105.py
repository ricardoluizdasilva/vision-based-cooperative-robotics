"""Experimental V421.0.5 conservative cooperative mission."""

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
from src.navigation.physical_feedback_v42105 import (
    create_feedback_v42105,
)
from src.navigation.physical_mission_planner_v42105 import (
    PhysicalMissionPlannerV42105,
)
from src.safety.sensor_freshness import boottime_ns


def check_scene(state, planner):

    return planner.validate_scene(state)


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


def run_mission(feedback, planner, report):

    transport = CooperativeTransport()

    adapter = ThymioPhysicalAdapter()

    capture = CooperativeTelemetryCapture()

    counts = report["physical_move_attempts"]

    with ExitStack() as cleanup:

        cleanup.callback(capture.close)
        capture.install()

        cleanup.callback(adapter.close)

        initial = adapter.connect()

        capture.bind_controller(
            adapter.controller
        )

        require(
            initial["stopped"] is True
            and initial["executor_loaded"] is True,
            "THYMIO_INITIAL_STATE_INVALID",
        )

        thymio_stopped(adapter, capture)

        cleanup.callback(transport.close)
        transport.connect()

        deadline = time.monotonic() + 45

        for _ in range(1):

            require(
                time.monotonic() < deadline,
                "MISSION_TIMEOUT",
            )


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

                check_scene(stationary, planner)

                decision = planner.decide(
                    stationary,
                    rid,
                )

                require(
                    decision["action"] == "FORWARD"
                    and decision["candidate_accepted"] is True
                    and decision["conservative_pass"] is True,
                    f"INITIAL_CANDIDATE_REJECTED:{rid}",
                )

                require(
                    counts[rid] < 1,
                    f"TRIAL_PULSE_LIMIT:{rid}",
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

                check_scene(before, planner)

                decision = planner.decide(
                    before,
                    rid,
                )

                require(
                    decision["action"] == "FORWARD"
                    and decision["candidate_accepted"] is True
                    and decision["conservative_pass"] is True,
                    "CANDIDATE_NO_LONGER_ACCEPTABLE",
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
                    "| CONSERVATIVE MARGIN:",
                    round(
                        decision["conservative_margin_cm"],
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

                check_scene(after, planner)

                observed_progress = (
                    after["robots"][rid]["y_cm"]
                    - before["robots"][rid]["y_cm"]
                )

                require(
                    observed_progress >= 0.2,
                    "INSUFFICIENT_OBSERVED_PROGRESS",
                )

                current_clearance = planner.estimate_clearance(
                    after,
                    rid,
                )

                record["after"] = after
                record["motion_metrics"] = metrics

                record["estimated_clearance_cm"] = (
                    current_clearance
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


                print(
                    "ACTION RESULT: PASS",
                    "| ADVANCE:",
                    round(metrics["longitudinal_cm"], 3),
                    "cm",
                    "| Y PROGRESS:",
                    round(observed_progress, 3),
                    "cm",
                    flush=True,
                )

            final = stationary_pair(
                feedback,
                boottime_ns(),
                transport.check_health,
            )

            check_scene(final, planner)

            require(
                counts == {"0": 1, "1": 1},
                "TRIAL_COUNTER_MISMATCH",
            )

            require(
                len(report["actions"]) == 2
                and all(
                    action["result"] == "PASS"
                    for action in report["actions"]
                ),
                "TRIAL_ACTIONS_INCOMPLETE",
            )

            verify_stationary(
                report["actions"][-1]["after"],
                final,
            )

            thymio_stopped(adapter, capture)

            remote_stopped(transport)

            remote_final = transport.send("COMPLETE")

            require(
                remote_final["trial_completed"] is True
                and remote_final["completed_pulses"] == 1
                and remote_final["physical_move_attempts"] == 1,
                "REMOTE_TRIAL_INCOMPLETE",
            )

            report["remote_final"] = remote_final
            report["final_observation"] = final
            report["trial_state"] = "TWO_PULSES_COMPLETED"



def main():

    parser = argparse.ArgumentParser()

    parser.add_argument(
        "--execute",
        action="store_true",
    )

    args = parser.parse_args()

    planner = PhysicalMissionPlannerV42105()

    feedback = create_feedback_v42105(
        create_feedback().validator
    )

    report = {
        "version": "V421.0.5-experimental",
        "experiment": "SUPERVISED_TWO_PULSE_TRIAL",
        "maximum_pulses": {"0": 1, "1": 1},
        "physical_move_attempts": {"0": 0, "1": 0},
        "actions": [],
        "trial_state": "NOT_STARTED",
        "navigation_authorized": False,
        "estimated_goals_reached": False,
        "physical_motion_bound_certified": False,
        "result": "FAIL",
    }

    try:

        state = stationary_pair(
            feedback,
            boottime_ns(),
        )

        report["initial_observation"] = state
        report["initial_safety"] = check_scene(
            state,
            planner,
        )

        for rid in ("0", "1"):

            robot = state["robots"][rid]

            expected_x = 22.0 if rid == "0" else 70.0

            require(
                abs(robot["x_cm"] - expected_x) <= 2.0
                and abs(robot["y_cm"] - 30.0) <= 2.0,
                f"OUTSIDE_INITIAL_TRIAL_REGION:{rid}",
            )

            require(
                85 <= robot["robot_heading_deg"] <= 95,
                f"INITIAL_HEADING_INVALID:{rid}",
            )

            decision = planner.decide(state, rid)

            require(
                decision["action"] == "FORWARD"
                and decision["candidate_accepted"] is True
                and decision["conservative_pass"] is True,
                f"PREFLIGHT_CANDIDATE_REJECTED:{rid}",
            )

            print(
                "ROBOT:", rid,
                "| MARGIN:",
                decision["conservative_margin_cm"],
            )

        if not args.execute:

            print("TWO-PULSE PREFLIGHT: PASS")
            print("PHYSICAL MOVE ATTEMPTS: 0")

            return 0

        print("SUPERVISED PHYSICAL TRIAL")
        print("ONE PULSE PER ROBOT")
        print("THYMIO FIRST, KEYESTUDIO SECOND")
        print("PHYSICAL POWER CUTOFF REQUIRED")
        print("NO AUTOMATIC RETRY")

        confirmation = input(
            "Type SUPERVISED TWO PULSE TRIAL: "
        )

        require(
            confirmation == "SUPERVISED TWO PULSE TRIAL",
            "OPERATOR_AUTHORIZATION_DENIED",
        )

        # Renew visual feedback after operator confirmation.
        current = stationary_pair(
            feedback,
            boottime_ns(),
        )

        verify_stationary(state, current)
        check_scene(current, planner)

        report["trial_state"] = "RUNNING"

        run_mission(
            feedback,
            planner,
            report,
        )

        require(
            report["trial_state"] == "TWO_PULSES_COMPLETED",
            "TRIAL_INCOMPLETE",
        )

        report["result"] = "PASS"

    except BaseException as error:  # noqa: BLE001

        report["trial_state"] = "FAULT"
        report["error"] = str(error)

        print("TRIAL ABORTED:", error)
        print("CUT MOTOR POWER AND VERIFY STOP")
        print("DO NOT RETRY AUTOMATICALLY")

    finally:

        if args.execute:

            stamp = datetime.now().strftime(
                "%Y%m%d_%H%M%S_%f"
            )

            output = (
                ROOT
                / "evidencias/missoes"
                / f"V42105_TWO_PULSE_TRIAL_{stamp}.json"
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
                ) + "\n"
            )

            print("TRIAL STATE:", report["trial_state"])
            print("RESULT:", report["result"])

            print(
                "PHYSICAL MOVE ATTEMPTS:",
                report["physical_move_attempts"],
            )

            print("REPORT:", output)

    return 0 if report["result"] == "PASS" else 1


if __name__ == "__main__":

    raise SystemExit(main())
