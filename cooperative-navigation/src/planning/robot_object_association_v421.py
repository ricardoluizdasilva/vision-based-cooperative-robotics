"""Experimental YOLO/ArUco association.

Planning and simulation only.
Associations require independent physical review.
"""

import math
from pathlib import Path

from src.planning.object_scene_v421 import (
    validate_detection,
)


def associate_robot_detections(
    perception, detection, catalog,
):

    if perception["navigation_authorized"] is not False:
        raise RuntimeError("UNEXPECTED_AUTHORIZATION")

    if catalog["physical_navigation_authorized"] is not False:
        raise RuntimeError("UNEXPECTED_CATALOG_AUTHORIZATION")

    if detection["result"] != "PASS":
        raise RuntimeError("INVALID_MARKER_DETECTION")

    if Path(perception["image"]).resolve() != Path(
        detection["image"]
    ).resolve():
        raise RuntimeError("IMAGE_MISMATCH")

    required_ids = {0, 1, 10, 11, 12, 13}

    if perception["fixed_references"] != [10, 11, 12, 13]:
        raise RuntimeError("INVALID_REFERENCES")

    markers = {
        item["id"]: item
        for item in detection["markers"]
    }

    if (
        set(markers) != required_ids
        or len(detection["markers"]) != len(required_ids)
        or detection["duplicate_ids"]
    ):
        raise RuntimeError("INVALID_MARKER_SET")

    objects = perception["objects"]

    for obj in objects:
        validate_detection(obj)

    identifiers = [obj["object_id"] for obj in objects]

    if len(identifiers) != len(set(identifiers)):
        raise RuntimeError("DUPLICATE_OBJECT_IDS")

    retained = []
    associations = []

    for obj in objects:

        rule = catalog["robot_association"].get(
            obj["class_name"].lower()
        )

        if rule is None:
            retained.append(obj)
            continue

        rid = rule["robot_id"]

        if (
            obj["class_id"] != rule["class_id"]
            or obj["target_candidate"] is not False
        ):
            retained.append(obj)
            continue

        robot = perception["robots"][str(rid)]

        if robot["inside_arena"] is not True:
            retained.append(obj)
            continue

        corners = markers[rid]["corners_px"]

        if (
            len(corners) != 4
            or not all(
                len(p) == 2
                and all(map(math.isfinite, p))
                for p in corners
            )
        ):
            raise RuntimeError("INVALID_MARKER_CORNERS")

        x1, y1, x2, y2 = obj["bbox_px"]

        containment = sum(
            x1 <= x <= x2 and y1 <= y <= y2
            for x, y in corners
        ) / 4

        area = abs(sum(
            corners[i][0] * corners[(i+1) % 4][1]
            - corners[(i+1) % 4][0] * corners[i][1]
            for i in range(4)
        )) / 2

        if area <= 0:
            raise RuntimeError("INVALID_MARKER_AREA")

        ratio = (x2-x1) * (y2-y1) / area

        distance = math.dist(
            obj["position_cm"],
            robot["marker_position_cm"],
        )

        associated = (
            containment >= rule["minimum_marker_containment"]
            and distance <= rule["maximum_distance_cm"]
            and ratio <= rule["maximum_bbox_marker_area_ratio"]
        )

        if not associated:
            retained.append(obj)
            continue

        associations.append({
            "detection": obj,
            "robot_id": rid,
            "marker_containment": containment,
            "distance_cm": distance,
            "bbox_marker_area_ratio": ratio,
            "reason": "EXPERIMENTAL_ROBOT_ASSOCIATION",
            "operator_review_required": True,
            "physical_validation_completed": False,
        })

    if len(associations) > 1:
        raise RuntimeError("AMBIGUOUS_ROBOT_ASSOCIATION")

    return retained, associations
