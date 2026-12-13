"""V417.4 - EXP45 individual object approach.

Historical perception data.
Experimental planning only.
"""

import json
import math

from pathlib import Path
from datetime import datetime

from src.planning.astar import OccupancyGrid
from src.planning.object_approach import (
    plan_object_approach,
)


ROOT = Path(__file__).resolve().parents[1]

SOURCE = (
    ROOT
    / "evidencias/objetos"
    / "V406_EXP22_validated_objects.json"
)

source = json.loads(SOURCE.read_text())

if source["navigation_authorized"] is not False:
    raise RuntimeError("INVALID_SOURCE_AUTHORIZATION")

robot_positions = {
    rid: tuple(
        robot["marker_position_cm"]
    )
    for rid, robot in source["robots"].items()
}

radii = {
    "0": math.hypot(11.0, 10.8) / 2 + 3.0,
    "1": math.hypot(16.0, 23.5) / 2 + 3.0,
}

object_radii = {
    1: 2.6,
    2: 5.75,
}

position_uncertainty_cm = 3.0

objects = [
    obj for obj in source["objects"]
    if obj.get("include_as_object") is True
    and obj.get("status") == "CONFIRMED_TARGET"
]

targets = [
    obj for obj in objects
    if obj.get("assigned_robot_id") == 1
]

if len(targets) != 1:
    raise RuntimeError("INVALID_TARGET_ASSIGNMENT")

target = targets[0]

obstacles = [{
    "name": "Thymio",
    "center_cm": robot_positions["0"],
    "radius_cm": radii["0"],
}]

for obj in objects:

    obstacles.append({
        "name": obj["physical_identity"],
        "center_cm": obj["position_cm"],
        "radius_cm": (
            object_radii[obj["object_id"]]
            + position_uncertainty_cm
        ),
    })

grid = OccupancyGrid(
    width=100.0,
    length=130.0,
    cell_size=5.0,
    robot_radius=radii["1"],
    obstacles=obstacles,
)

target_radius = (
    object_radii[target["object_id"]]
    + position_uncertainty_cm
)

report = {
    "version": "V417.4",
    "experiment": "EXP45_OBJECT_APPROACH",
    "robot_id": "1",
    "robot": "Keyestudio",
    "source": str(SOURCE),
    "source_experiment": "EXP22",
    "historical_perception": True,
    "simulation_only": True,
    "physical_commands_sent": 0,
    "navigation_authorized": False,
    "physical_position_validated": False,
    "start_cm": robot_positions["1"],
    "stationary_thymio_cm": robot_positions["0"],
    "robot_radius_cm": radii["1"],
    "target": target,
    "obstacles": obstacles,
    "result": "FAIL",
}

try:

    plan = plan_object_approach(
        grid=grid,
        start=robot_positions["1"],
        target_position=target["position_cm"],
        target_radius=target_radius,
        approach_margin_cm=5.0,
    )

    report["plan"] = plan
    report["result"] = "PASS"

    print("TARGET:", target["physical_identity"])
    print("TARGET POSITION:", target["position_cm"])
    print("START:", robot_positions["1"])

    for key, value in plan.items():
        print(key.upper() + ":", value)

except Exception as error:

    report["error"] = str(error)
    print("ERROR:", error)

output = (
    ROOT / "evidencias/planeamento/metricas"
    / (
        "V4174_EXP45_OBJECT_APPROACH_"
        + datetime.now().strftime(
            "%Y%m%d_%H%M%S_%f"
        )
        + ".json"
    )
)

output.parent.mkdir(
    parents=True,
    exist_ok=True,
)

output.write_text(
    json.dumps(report, indent=2, allow_nan=False)
    + "\n"
)

print("=" * 65)
print("RESULT:", report["result"])
print("PHYSICAL COMMANDS SENT: 0")
print("NAVIGATION AUTHORIZED: FALSE")
print("REPORT:", output)

raise SystemExit(
    0 if report["result"] == "PASS" else 1
)
