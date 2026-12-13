"""EXP30 - Central safety supervisor integration.

Deterministic replay of EXP29 simulated navigation.
No physical motor access.
"""

import json
import math
import sys

from pathlib import Path
from datetime import datetime
from collections import Counter

ROOT = Path(__file__).resolve().parents[1]

sys.path.insert(0, str(ROOT))

from src.safety.models import MotionRequest
from src.safety.validators import SafetyValidator
from src.safety.supervisor import CentralSafetySupervisor


def require(condition, reason):

    if not condition:
        raise RuntimeError(reason)


safety = json.loads(
    (
        ROOT
        / "config/safety/safety_v408_simulation.json"
    ).read_text()
)

planner = json.loads(
    (
        ROOT
        / "config/planning/planner_v406.json"
    ).read_text()
)

evidence = ROOT / "evidencias/seguranca/metricas"

source = (
    evidence
    / "V40831_EXP29_ASTAR_INCREMENTAL_20261206_201841_814190.json"
)

previous = json.loads(source.read_text())

require(previous["result"] == "PASS", "EXP29_NOT_VALID")

report = {
    "version": "V408.4",
    "experiment": "EXP30",
    "source": source.name,
    "simulation_only": True,
    "physical_commands_sent": 0,
    "navigation_authorized": False,
    "results": [],
}


def make_perception(
    robot_id,
    pose,
    other_pose,
    frame,
    now_ns,
    session,
):

    other_id = "1" if robot_id == "0" else "0"

    return {
        "session": session,
        "frame_id": frame,
        "timestamp_monotonic_ns": now_ns,
        "localization_valid": True,
        "fixed_references": [10, 11, 13],
        "navigation_authorized": False,
        "robots": {
            robot_id: {
                "x_cm": pose["x_cm"],
                "y_cm": pose["y_cm"],
                "robot_heading_deg": (
                    pose["heading_deg"] % 360
                ),
                "inside_arena": True,
            },
            other_id: {
                "x_cm": other_pose[0],
                "y_cm": other_pose[1],
                "robot_heading_deg": 0.0,
                "inside_arena": True,
            },
        },
    }


def select_stationary_pose(
    history,
    validator,
    robot_id,
):

    other_id = "1" if robot_id == "0" else "0"

    minimum_separation = (
        validator.radii[robot_id]
        + validator.radii[other_id]
        + 2.0
    )

    points = []

    for step in history:

        for key in ("before", "after"):

            pose = step[key]

            points.append(
                (pose["x_cm"], pose["y_cm"])
            )

    candidates = [
        (20.0, 20.0),
        (20.0, 110.0),
        (80.0, 20.0),
        (80.0, 110.0),
    ]

    valid = []

    for candidate in candidates:

        clearance = min(
            math.dist(candidate, p)
            for p in points
        )

        if clearance > minimum_separation:

            valid.append(
                (clearance, candidate)
            )

    require(
        bool(valid),
        "NO_STATIONARY_ROBOT_POSITION",
    )

    return max(valid)[1]


for scenario in previous["results"]:

    if scenario["status"] != "PASS":
        continue

    name = scenario["robot"]

    robot_id = (
        "0" if name == "Thymio" else "1"
    )

    duration = (
        500 if robot_id == "0" else 100
    )

    navigation = scenario["navigation"]
    history = navigation["history"]

    validator = SafetyValidator(
        safety,
        planner,
    )

    supervisor = CentralSafetySupervisor(
        validator
    )

    obstacles = list(scenario["obstacles"])

    result = {
        "robot": name,
        "scenario": scenario["scenario"],
        "expected_impulses": len(history),
        "authorized_impulses": 0,
        "confirmed_stops": 0,
        "status": "FAIL",
        "decisions": [],
    }

    try:

        if scenario["scenario"] == "EXP29C":

            require(
                len(obstacles) == 1,
                "INVALID_ROBOT_OBSTACLE",
            )

            other_pose = tuple(
                obstacles[0]["center_cm"]
            )

            # The supervisor already accounts
            # for the second robot.
            obstacles = []

        else:

            other_pose = select_stationary_pose(
                history,
                validator,
                robot_id,
            )

        result["stationary_robot_position"] = (
            other_pose
        )

        now_ns = 1_000_000_000

        frame = 1

        session = (
            f"EXP30-{name}-{scenario['scenario']}"
        )

        perception = make_perception(
            robot_id,
            navigation["initial_pose"],
            other_pose,
            frame,
            now_ns,
            session,
        )

        decision = supervisor.arm(
            perception,
            communication_ok=True,
            both_stopped=True,
            now_ns=now_ns,
        )

        require(
            decision.state == "READY",
            decision.reason,
        )

        for step in history:

            frame += 1
            now_ns += 1_000_000

            perception = make_perception(
                robot_id,
                step["before"],
                other_pose,
                frame,
                now_ns,
                session,
            )

            request = MotionRequest(
                robot_id=robot_id,
                goal_x_cm=step["after"]["x_cm"],
                goal_y_cm=step["after"]["y_cm"],
                duration_ms=duration,
            )

            decision = supervisor.request_motion(
                request,
                perception,
                obstacles,
                communication_ok=True,
                both_stopped=True,
                now_ns=now_ns,
            )

            result["decisions"].append({
                "step": step["step"],
                "action": step["action"],
                "authorization": decision.to_dict(),
            })

            require(
                decision.simulated_motion_authorized,
                decision.reason,
            )

            require(
                decision.navigation_authorized
                is False,
                "PHYSICAL_AUTHORIZATION_FORBIDDEN",
            )

            result["authorized_impulses"] += 1

            now_ns += duration * 1_000_000
            frame += 1

            updated = make_perception(
                robot_id,
                step["after"],
                other_pose,
                frame,
                now_ns,
                session,
            )

            decision = supervisor.tick(
                updated,
                communication_ok=True,
                now_ns=now_ns,
            )

            require(
                decision.state == "STOPPING",
                decision.reason,
            )

            require(
                decision.stop_required,
                "STOP_NOT_REQUESTED",
            )

            now_ns += 1_000_000

            decision = supervisor.confirm_stop(
                both_stopped=True,
                now_ns=now_ns,
            )

            require(
                decision.state == "READY",
                decision.reason,
            )

            result["confirmed_stops"] += 1

        final = supervisor.complete(
            both_stopped=True
        )

        require(
            final.state == "COMPLETED",
            final.reason,
        )

        result["status"] = "PASS"

    except Exception as error:

        result["error"] = str(error)

    result["final_supervisor_state"] = (
        supervisor.state.value
    )

    report["results"].append(result)

    print("\n" + "=" * 65)
    print("ROBOT:", name)
    print("SCENARIO:", scenario["scenario"])
    print("STATUS:", result["status"])
    print("EXPECTED IMPULSES:", len(history))
    print(
        "AUTHORIZED:",
        result["authorized_impulses"],
    )
    print(
        "CONFIRMED STOPS:",
        result["confirmed_stops"],
    )
    print(
        "FINAL SUPERVISOR STATE:",
        result["final_supervisor_state"],
    )
    print("ERROR:", result.get("error"))


passed = sum(
    item["status"] == "PASS"
    for item in report["results"]
)

report["passed"] = passed
report["total"] = len(report["results"])

report["authorized_impulses"] = sum(
    item["authorized_impulses"]
    for item in report["results"]
)

report["confirmed_stops"] = sum(
    item["confirmed_stops"]
    for item in report["results"]
)

report["result"] = (
    "PASS"
    if passed == 6 and report["total"] == 6
    else "FAIL"
)

stamp = datetime.now().strftime(
    "%Y%m%d_%H%M%S_%f"
)

output = (
    evidence
    / f"V408_EXP30_SUPERVISOR_{stamp}.json"
)

output.write_text(
    json.dumps(report, indent=2, allow_nan=False)
    + "\n"
)

print("\n" + "=" * 65)
print("FINAL RESULT:", report["result"])
print("SCENARIOS:", passed, "/", report["total"])
print(
    "AUTHORIZED IMPULSES:",
    report["authorized_impulses"],
)
print(
    "CONFIRMED STOPS:",
    report["confirmed_stops"],
)
print("PHYSICAL COMMANDS SENT: 0")
print("REPORT:", output)

raise SystemExit(
    0 if report["result"] == "PASS" else 1
)
