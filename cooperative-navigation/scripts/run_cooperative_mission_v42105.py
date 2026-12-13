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
    MAXIMUM_PULSES,
    PhysicalMissionPlannerV42105,
)
from src.navigation.stationary_feedback_v42105 import (
    stationary_pair_extended,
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

                def stationary_health():

                    transport.check_health()

                    require(
                        time.monotonic() < deadline,
                        "MISSION_TIMEOUT",
                    )

                    remote_stopped(transport)

                    require(
                        adapter.status()["stopped"] is True,
                        "THYMIO_STOP_UNCONFIRMED",
                    )

                stationary = stationary_pair_extended(
                    feedback,
                    boottime_ns(),
                    stationary_health,
                )

                check_scene(stationary, planner)

                decision = planner.decide(
                    stationary,
                    rid,
                )

                if decision["action"] == "STOP":

                    terminal = planner.classify_stop(
                        decision
                    )

                    print(
                        "ROBOT:", rid,
                        "| STATE:", terminal,
                        "| REASON:", decision["reason"],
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

                progress = True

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

            remote_stopped(transport)

            thymio_stopped(adapter, capture)

            final = stationary_pair_extended(
                feedback,
                boottime_ns(),
                stationary_health,
            )

            check_scene(final, planner)

            if not progress:

                terminal = {}

                final_decisions = {}

                for rid in ("0", "1"):

                    decision = planner.decide(final, rid)

                    final_decisions[rid] = decision

                    require(
                        decision["action"] == "STOP",
                        "INCONSISTENT_TERMINATION",
                    )

                    terminal[rid] = planner.classify_stop(
                        decision
                    )

                require(
                    all(counts[rid] > 0 for rid in ("0", "1")),
                    "BOTH_ROBOTS_MUST_PARTICIPATE",
                )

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
                report["final_decisions"] = final_decisions
                report["robot_states"] = terminal

                reached = all(
                    value == "ESTIMATED_TARGET_REACHED"
                    for value in terminal.values()
                )

                report["estimated_goals_reached"] = reached

                report["mission_state"] = (
                    "ESTIMATED_TARGET_REACHED"
                    if reached
                    else "CONSERVATIVE_STOP"
                )

                report["estimated_clearances_cm"] = {
                    rid: planner.estimate_clearance(final, rid)
                    for rid in ("0", "1")
                }

                break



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
        "experiment": "CONSERVATIVE_COOPERATIVE_MISSION",
        "scenario": "C",
        "maximum_pulses": MAXIMUM_PULSES,
        "physical_move_attempts": {"0": 0, "1": 0},
        "actions": [],
        "mission_state": "NOT_STARTED",
        "estimated_goals_reached": False,
        "independent_physical_goal_validation": False,
        "physical_motion_bound_certified": False,
        "navigation_authorized": False,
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

        decisions = {}

        for rid in ("0", "1"):

            robot = state["robots"][rid]

            expected_x = 22.0 if rid == "0" else 70.0

            require(
                abs(robot["x_cm"] - expected_x) <= 2.0
                and abs(robot["y_cm"] - 30.0) <= 2.0,
                f"OUTSIDE_INITIAL_MISSION_REGION:{rid}",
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
                f"INITIAL_CANDIDATE_REJECTED:{rid}",
            )

            decisions[rid] = decision

            print(
                "ROBOT:", rid,
                "| ACTION:", decision["action"],
                "| MARGIN:",
                decision["conservative_margin_cm"],
            )

        report["initial_decisions"] = decisions

        if not args.execute:

            print("FULL MISSION PREFLIGHT: PASS")
            print("PHYSICAL MOVE ATTEMPTS: 0")

            return 0

        print("SUPERVISED CONSERVATIVE COOPERATIVE MISSION")
        print("SCENARIO C")
        print("FORWARD ONLY")
        print("SEQUENTIAL EXECUTION")
        print("MAXIMUM PULSES: 25 PER ROBOT")
        print("MISSION COORDINATION TIMEOUT: 175 s")
        print("PHYSICAL CONTAINMENT REQUIRED")
        print("OPERATOR AND MOTOR POWER CUTOFF REQUIRED")
        print("NO AUTOMATIC RETRY")

        confirmation = input(
            "Type SUPERVISED CONSERVATIVE MISSION: "
        )

        require(
            confirmation == "SUPERVISED CONSERVATIVE MISSION",
            "OPERATOR_AUTHORIZATION_DENIED",
        )

        current = stationary_pair(
            feedback,
            boottime_ns(),
        )

        verify_stationary(state, current)

        check_scene(current, planner)

        report["mission_state"] = "RUNNING"

        run_mission(
            feedback,
            planner,
            report,
        )

        require(
            report["mission_state"] in (
                "CONSERVATIVE_STOP",
                "ESTIMATED_TARGET_REACHED",
            ),
            "MISSION_TERMINATION_INVALID",
        )

        require(
            all(
                action["result"] == "PASS"
                for action in report["actions"]
            ),
            "MISSION_ACTIONS_INCOMPLETE",
        )

        report["result"] = "PASS"

    except BaseException as error:  # noqa: BLE001

        report["mission_state"] = "FAULT"
        report["error"] = str(error)

        print("MISSION ABORTED:", error)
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
                / f"V42105_FULL_PHYSICAL_MISSION_{stamp}.json"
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
                ) + chr(10)
            )

            print("MISSION STATE:", report["mission_state"])
            print("RESULT:", report["result"])

            print(
                "PHYSICAL MOVE ATTEMPTS:",
                report["physical_move_attempts"],
            )

            print(
                "ESTIMATED CLEARANCES:",
                report.get("estimated_clearances_cm"),
            )

            print("REPORT:", output)

    return 0 if report["result"] == "PASS" else 1


if __name__ == "__main__":

    raise SystemExit(main())
