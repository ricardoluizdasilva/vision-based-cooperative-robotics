"""V420 - Automatic mission initialization.

Fresh arena acquisition and automatic object localization.
No physical motor access.
"""

import argparse
import json
import math
import subprocess
from datetime import datetime
from pathlib import Path

from src.planning.astar import OccupancyGrid
from src.planning.object_approach import plan_object_approach
from src.planning.object_scene_v421 import build_object_scene
from src.planning.robot_object_association_v421 import (
    associate_robot_detections,
)

ROOT = Path(__file__).resolve().parents[1]
CONDA = Path("/dados/ambientes/miniforge3/bin/conda")


def load(path):
    return json.loads(path.read_text())


def require(condition, reason):
    if not condition:
        raise RuntimeError(reason)


def run(*args):
    subprocess.run(
        [str(arg) for arg in args],
        cwd=ROOT,
        check=True,
        timeout=120,
    )



def bbox_iou(a, b):

    x1 = max(a[0], b[0])
    y1 = max(a[1], b[1])
    x2 = min(a[2], b[2])
    y2 = min(a[3], b[3])

    intersection = (
        max(0.0, x2 - x1)
        * max(0.0, y2 - y1)
    )

    area_a = (
        max(0.0, a[2] - a[0])
        * max(0.0, a[3] - a[1])
    )

    area_b = (
        max(0.0, b[2] - b[0])
        * max(0.0, b[3] - b[1])
    )

    union = area_a + area_b - intersection

    return intersection / union if union > 0 else 0.0


def resolve_overlapping_objects(objects):

    ordered = sorted(
        objects,
        key=lambda obj: obj["confidence"],
        reverse=True,
    )

    retained = []
    suppressed = []

    for obj in ordered:

        duplicate = None

        for previous in retained:

            if previous["class_name"].lower() != "cup":
                continue

            if obj["class_name"].lower() != "bowl":
                continue

            if not (
                previous["inside_arena"]
                and obj["inside_arena"]
            ):
                continue

            distance = math.dist(
                obj["position_cm"],
                previous["position_cm"],
            )

            overlap = bbox_iou(
                obj["bbox_px"],
                previous["bbox_px"],
            )

            if (
                overlap >= 0.70
                and distance <= 0.50
                and obj["confidence"]
                <= previous["confidence"] * 0.50
            ):

                duplicate = {
                    "retained": previous,
                    "suppressed": obj,
                    "iou": overlap,
                    "distance_cm": distance,
                    "reason": "OVERLAPPING_CUP_BOWL",
                }

                break

        if duplicate is None:
            retained.append(obj)
        else:
            suppressed.append(duplicate)

    return retained, suppressed


def main():

    parser = argparse.ArgumentParser()

    parser.add_argument(
        "--target",
        default="cup",
    )

    args = parser.parse_args()

    stamp = datetime.now().strftime(
        "%Y%m%d_%H%M%S_%f"
    )

    stem = f"V421_MISSION_{stamp}"

    image = (
        ROOT / "evidencias/capturas"
        / f"{stem}.jpg"
    )

    image.parent.mkdir(
        parents=True,
        exist_ok=True,
    )

    print("=== CAPTURING CURRENT ARENA ===")

    run(
        "rpicam-still",
        "--width", "4056",
        "--height", "3040",
        "--nopreview",
        "--timeout", "2000",
        "-o", image,
    )

    print("=== DETECTING ROBOTS ===")

    run(
        CONDA, "run",
        "--no-capture-output",
        "-n", "thymio",
        "python", "-u",
        "scripts/detectar_marcadores.py",
        image,
    )

    detection = image.with_suffix(".json")
    markers = load(detection)

    require(
        markers["result"] == "PASS",
        "INVALID_MARKER_DETECTION",
    )

    print("=== METRIC LOCALIZATION ===")

    run(
        "/usr/bin/python3", "-u",
        "scripts/localizar_robots_v421.py",
        "--detection", detection,
    )

    print("=== DETECTING CURRENT OBJECTS ===")

    run(
        CONDA, "run",
        "--no-capture-output",
        "-n", "thymio-yolo",
        "python", "-u",
        "scripts/localizar_objetos_v421.py",
        "--image", image,
        "--model", "recursos/models/yolov8n.pt",
        "--confidence", "0.15",
        "--imgsz", "2048",
    )

    perception_path = (
        ROOT / "evidencias/objetos"
        / f"{stem}.json"
    )

    perception = load(perception_path)

    require(
        Path(perception["image"]).resolve()
        == image.resolve(),
        "IMAGE_MISMATCH",
    )

    require(
        perception["fixed_references"]
        == [10, 11, 12, 13],
        "FOUR_REFERENCES_REQUIRED",
    )

    raw_objects = perception["objects"]

    catalog = load(
        ROOT / "config/objects/object_catalog_v421.json"
    )

    filtered_objects, robot_associations = (
        associate_robot_detections(
            perception, markers, catalog
        )
    )

    scene = build_object_scene(
        filtered_objects,
        catalog,
        args.target,
    )

    print("ROBOT ASSOCIATIONS:", len(robot_associations))

    objects = scene["retained_objects"]
    suppressed = scene["suppressed_detections"]

    print("RAW DETECTIONS:", len(raw_objects))
    print("RETAINED DETECTIONS:", len(objects))
    print("SUPPRESSED DETECTIONS:", len(suppressed))

    for item in suppressed:
        print(
            "DUPLICATE RESOLVED:",
            item["suppressed"]["class_name"],
            "IOU:", round(item["iou"], 4),
            "DISTANCE CM:",
            round(item["distance_cm"], 4),
        )

    target = scene["target"]

    planner = load(
        ROOT / "config/planning/planner_v406.json"
    )

    kinematics = load(
        ROOT / "config/robots/kinematics_v421.json"
    )

    arena = planner["arena"]

    radii = {
        rid: (
            math.hypot(
                robot["width_cm"],
                robot["length_cm"],
            ) / 2
            + robot["safety_margin_cm"]
        )
        for rid, robot in planner["robots"].items()
    }

    poses = {}

    for rid in ("0", "1"):

        robot = perception["robots"][rid]

        require(
            robot["inside_arena"] is True,
            "ROBOT_OUTSIDE_ARENA",
        )

        x, y = robot["marker_position_cm"]

        heading = (
            robot["marker_edge_angle_deg"]
            + kinematics["robots"][rid][
                "heading_offset_deg"
            ]
        ) % 360

        require(
            all(map(math.isfinite, (x, y, heading))),
            "INVALID_ROBOT_POSE",
        )

        poses[rid] = {
            "x_cm": x,
            "y_cm": y,
            "heading_deg": heading,
        }

    target_radius = scene["target_radius_cm"]

    obstacles = [
        {
            "name": "Thymio",
            "center_cm": (
                poses["0"]["x_cm"],
                poses["0"]["y_cm"],
            ),
            "radius_cm": radii["0"],
        },
        *scene["object_obstacles"],
    ]

    grid = OccupancyGrid(
        width=arena["width_cm"],
        length=arena["length_cm"],
        cell_size=arena["cell_size_cm"],
        robot_radius=radii["1"],
        obstacles=obstacles,
    )

    start = (
        poses["1"]["x_cm"],
        poses["1"]["y_cm"],
    )

    plan = plan_object_approach(
        grid=grid,
        start=start,
        target_position=target["position_cm"],
        target_radius=target_radius,
        approach_margin_cm=5.0,
    )

    report = {
        "version": "V421.0-experimental",
        "multi_object_scene": True,
        "fixed_references": [10, 11, 12, 13],
        "geometry_experimental": True,
        "cooperative_execution_validated": False,
        "object_catalog": catalog["version"],
        "raw_objects": raw_objects,
        "robot_associations": robot_associations,
        "semantic_review_required": True,
        "simulation_only": True,
        "retained_objects": objects,
        "suppressed_detections": suppressed,
        "duplicate_resolution_experimental": True,
        "mission_id": stem,
        "result": "PASS",
        "source_image": str(image),
        "source_perception": str(perception_path),
        "historical_perception": False,
        "robot_id": "1",
        "poses": poses,
        "target": target,
        "target_radius_cm": target_radius,
        "robot_radius_cm": radii["1"],
        "arena": arena,
        "obstacles": obstacles,
        "plan": plan,
        "physical_position_validated": False,
        "physical_commands_sent": 0,
        "navigation_authorized": False,
    }

    output = (
        ROOT / "evidencias/missoes"
        / f"{stem}.json"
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

    print("=" * 65)
    print("V421 EXPERIMENTAL MISSION INITIALIZATION")
    print("TARGET:", target["class_name"])
    print("TARGET POSITION:", target["position_cm"])
    print("KEYESTUDIO:", poses["1"])
    print("THYMIO:", poses["0"])
    print("APPROACH GOAL:", plan["goal_cm"])
    print("PATH:", plan["path_cm"])
    print("PATH LENGTH CM:", plan["path_length_cm"])
    print("HISTORICAL PERCEPTION: FALSE")
    print("RESULT: PASS")
    print("PHYSICAL COMMANDS SENT: 0")
    print("REPORT:", output)


if __name__ == "__main__":
    main()
