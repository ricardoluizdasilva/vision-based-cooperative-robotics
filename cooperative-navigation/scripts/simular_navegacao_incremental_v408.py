"""EXP28 - Closed-loop incremental navigation."""

import json
import sys
import time

from pathlib import Path
from datetime import datetime


ROOT = Path(__file__).resolve().parents[1]

sys.path.insert(0, str(ROOT))

from src.navigation.incremental_controller import (
    Pose,
    Waypoint,
    MotionProfile,
    IncrementalController,
)

from src.navigation.incremental_simulator import (
    IncrementalSimulator,
)


keyestudio_model = json.loads(
    (
        ROOT
        / "config/robots/motion_model_keyestudio_v407.json"
    ).read_text()
)

actions = keyestudio_model["actions"]

keyestudio = MotionProfile(
    forward_cm=actions["FORWARD"]["metrics"][
        "longitudinal_displacement_cm"
    ]["mean"],
    left_deg=actions["TURN_LEFT"]["metrics"][
        "rotation_deg"
    ]["mean"],
    right_deg=actions["TURN_RIGHT"]["metrics"][
        "rotation_deg"
    ]["mean"],
    duration_ms=100,
)

# Historical V308 motion model.
thymio = MotionProfile(
    forward_cm=1.6,
    left_deg=22.5,
    right_deg=-22.5,
    duration_ms=500,
)

robots = {
    "Thymio": thymio,
    "Keyestudio": keyestudio,
}

scenarios = [
    {
        "id": "EXP28A",
        "name": "STRAIGHT",
        "start": Pose(25, 30, 0),
        "waypoints": [
            Waypoint(75, 30),
        ],
    },
    {
        "id": "EXP28B",
        "name": "L_SHAPE",
        "start": Pose(25, 30, 0),
        "waypoints": [
            Waypoint(75, 30),
            Waypoint(75, 100),
        ],
    },
    {
        "id": "EXP28C",
        "name": "U_SHAPE",
        "start": Pose(25, 30, 90),
        "waypoints": [
            Waypoint(25, 100),
            Waypoint(75, 100),
            Waypoint(75, 30),
        ],
    },
]

report = {
    "version": "V408.2",
    "experiment": "EXP28",
    "simulation_only": True,
    "physical_commands_sent": 0,
    "navigation_authorized": False,
    "results": [],
}


def arena_center_bounds(before, after):

    # Center-only bounds check.
    # This is not a footprint or collision check.

    return (
        0 <= before.x_cm <= 100
        and 0 <= before.y_cm <= 130
        and 0 <= after.x_cm <= 100
        and 0 <= after.y_cm <= 130
    )


print("=" * 70)
print("V408.2 - CLOSED-LOOP INCREMENTAL NAVIGATION")
print("SIMULATION ONLY")
print("=" * 70)

for robot, profile in robots.items():

    controller = IncrementalController(
        profile,
        goal_tolerance_cm=2.0,
        heading_tolerance_deg=5.0,
    )

    simulator = IncrementalSimulator(
        controller,
        max_steps=500,
        segment_validator=arena_center_bounds,
    )

    for scenario in scenarios:

        started = time.perf_counter()

        result = simulator.navigate(
            scenario["start"],
            scenario["waypoints"],
        )

        result.update({
            "robot": robot,
            "scenario": scenario["id"],
            "scenario_name": scenario["name"],
            "computation_ms": (
                time.perf_counter() - started
            ) * 1000,
        })

        report["results"].append(result)

        print("\n" + "=" * 70)
        print("ROBOT:", robot)
        print("SCENARIO:", scenario["id"])
        print("STATUS:", result["status"])
        print("REASON:", result["reason"])
        print(
            "WAYPOINTS:",
            len(result["completed_waypoints"]),
            "/",
            result["total_waypoints"],
        )
        print("IMPULSES:", result["total_impulses"])
        print("ACTIONS:", result["action_counts"])
        print("FINAL POSE:", result["final_pose"])
        print(
            "NOMINAL MOTION TIME S:",
            result["nominal_motion_time_s"],
        )

        for waypoint in result["completed_waypoints"]:

            print(
                "WAYPOINT",
                waypoint["waypoint_index"],
                "| ERROR CM:",
                round(
                    waypoint["distance_error_cm"],
                    4,
                ),
            )

passed = sum(
    result["status"] == "PASS"
    for result in report["results"]
)

report["passed"] = passed
report["total"] = len(report["results"])

report["result"] = (
    "PASS"
    if passed == report["total"]
    else "FAIL"
)

stamp = datetime.now().strftime(
    "%Y%m%d_%H%M%S_%f"
)

output = (
    ROOT
    / "evidencias/seguranca/metricas"
    / f"V408_EXP28_INCREMENTAL_{stamp}.json"
)

output.parent.mkdir(
    parents=True,
    exist_ok=True,
)

output.write_text(
    json.dumps(report, indent=2, allow_nan=False)
    + "\n"
)

print("\n" + "=" * 70)
print("FINAL RESULT:", report["result"])
print("PASSED:", passed, "/", report["total"])
print("PHYSICAL COMMANDS SENT: 0")
print("REPORT:", output)

raise SystemExit(
    0 if report["result"] == "PASS" else 1
)
