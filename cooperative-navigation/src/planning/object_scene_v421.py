"""Experimental multi-object scene model.

V420.4.5a - Planning and simulation only.
"""

import math


def bbox_iou(a, b):

    x1 = max(a[0], b[0])
    y1 = max(a[1], b[1])
    x2 = min(a[2], b[2])
    y2 = min(a[3], b[3])

    intersection = (
        max(0.0, x2 - x1)
        * max(0.0, y2 - y1)
    )

    area_a = (a[2] - a[0]) * (a[3] - a[1])
    area_b = (b[2] - b[0]) * (b[3] - b[1])

    union = area_a + area_b - intersection

    return intersection / union if union > 0 else 0.0


def validate_detection(obj):

    confidence = obj["confidence"]
    position = obj["position_cm"]
    bbox = obj["bbox_px"]

    if not (
        math.isfinite(confidence)
        and 0 <= confidence <= 1
    ):
        raise RuntimeError("INVALID_OBJECT_CONFIDENCE")

    if (
        len(position) != 2
        or not all(map(math.isfinite, position))
    ):
        raise RuntimeError("INVALID_OBJECT_POSITION")

    if (
        len(bbox) != 4
        or not all(map(math.isfinite, bbox))
        or bbox[2] <= bbox[0]
        or bbox[3] <= bbox[1]
    ):
        raise RuntimeError("INVALID_OBJECT_BOUNDING_BOX")

    if obj["inside_arena"] is not True:
        raise RuntimeError("OBJECT_OUTSIDE_ARENA")


def resolve_duplicates(objects, catalog):

    rules = catalog["duplicate_resolution"]["cup_bowl"]

    for obj in objects:
        validate_detection(obj)

    identifiers = [obj["object_id"] for obj in objects]

    if len(identifiers) != len(set(identifiers)):
        raise RuntimeError("DUPLICATE_OBJECT_IDS")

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

            if (
                previous["class_name"].lower() != "cup"
                or obj["class_name"].lower() != "bowl"
            ):
                continue

            if previous["confidence"] <= 0:
                continue

            overlap = bbox_iou(
                previous["bbox_px"],
                obj["bbox_px"],
            )

            distance = math.dist(
                previous["position_cm"],
                obj["position_cm"],
            )

            ratio = (
                obj["confidence"]
                / previous["confidence"]
            )

            for rule_name in ("standard", "high_overlap", "near_identical"):

                rule = rules[rule_name]

                if (
                    overlap >= rule["minimum_iou"]
                    and distance <= rule["maximum_distance_cm"]
                    and ratio <= rule["maximum_confidence_ratio"]
                ):

                    duplicate = {
                        "retained": previous,
                        "suppressed": obj,
                        "iou": overlap,
                        "distance_cm": distance,
                        "confidence_ratio": ratio,
                        "rule": rule_name,
                        "reason": "OVERLAPPING_CUP_BOWL",
                    }

                    break

            if duplicate is not None:
                break

        if duplicate is None:
            retained.append(obj)
        else:
            suppressed.append(duplicate)

    return retained, suppressed


def build_object_scene(objects, catalog, target_class):

    if catalog["physical_navigation_authorized"] is not False:
        raise RuntimeError("UNEXPECTED_PHYSICAL_AUTHORIZATION")

    retained, suppressed = resolve_duplicates(
        objects,
        catalog,
    )

    definitions = catalog["objects"]

    obstacles = []
    targets = []

    for obj in retained:

        name = obj["class_name"].lower()

        if name not in definitions:
            raise RuntimeError(
                f"UNCHARACTERIZED_OBJECT: {name}"
            )

        definition = definitions[name]

        if obj["class_id"] != definition["class_id"]:
            raise RuntimeError("OBJECT_CLASS_MISMATCH")

        radius = definition["occupancy_radius_cm"]

        physical_radius = definition["physical_radius_cm"]
        margin = definition["safety_margin_cm"]

        if not (
            all(map(math.isfinite, (
                radius, physical_radius, margin
            )))
            and physical_radius > 0
            and margin >= 0
            and radius >= physical_radius + margin
        ):
            raise RuntimeError("INVALID_OBJECT_RADIUS")

        obstacles.append({
            "name": name,
            "object_id": obj["object_id"],
            "center_cm": obj["position_cm"],
            "radius_cm": radius,
            "physical_radius_cm": physical_radius,
            "safety_margin_cm": margin,
        })

        if (
            name == target_class.lower()
            and obj["target_candidate"] is True
            and definition["target_candidate"] is True
        ):
            targets.append(obj)

    if len(targets) != 1:
        raise RuntimeError(
            "TARGET_NOT_UNIQUE_OR_NOT_DETECTED"
        )

    target = targets[0]

    return {
        "raw_objects": objects,
        "retained_objects": retained,
        "suppressed_detections": suppressed,
        "target": target,
        "target_radius_cm": definitions[
            target["class_name"].lower()
        ]["occupancy_radius_cm"],
        "object_obstacles": obstacles,
        "physical_navigation_authorized": False,
    }
