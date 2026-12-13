"""Multi-object scene regression tests."""

import json
import unittest
from pathlib import Path

from src.planning.object_scene_v420 import (
    build_object_scene,
)


class ObjectSceneTests(unittest.TestCase):

    def setUp(self):

        self.catalog = json.loads(
            Path(
                "config/objects/object_catalog_v420.json"
            ).read_text()
        )

        self.objects = [
            {
                "object_id": 0,
                "class_id": 39,
                "class_name": "bottle",
                "confidence": 0.46,
                "bbox_px": [100, 100, 200, 300],
                "position_cm": [25.0, 104.0],
                "inside_arena": True,
                "target_candidate": True,
            },
            {
                "object_id": 1,
                "class_id": 41,
                "class_name": "cup",
                "confidence": 0.40,
                "bbox_px": [500, 100, 700, 300],
                "position_cm": [81.0, 98.0],
                "inside_arena": True,
                "target_candidate": True,
            },
            {
                "object_id": 2,
                "class_id": 45,
                "class_name": "bowl",
                "confidence": 0.21,
                "bbox_px": [501, 100, 701, 300],
                "position_cm": [81.05, 98.03],
                "inside_arena": True,
                "target_candidate": False,
            },
        ]

    def build(self, target="cup"):
        return build_object_scene(
            self.objects,
            self.catalog,
            target,
        )

    def test_select_cup(self):
        scene = self.build()
        self.assertEqual(
            scene["target"]["class_name"], "cup"
        )
        self.assertEqual(scene["target_radius_cm"], 8.75)

    def test_select_bottle(self):
        scene = self.build("bottle")
        self.assertEqual(
            scene["target"]["class_name"], "bottle"
        )
        self.assertEqual(scene["target_radius_cm"], 5.5)

    def test_high_overlap_duplicate(self):
        scene = self.build()
        self.assertEqual(len(scene["raw_objects"]), 3)
        self.assertEqual(len(scene["retained_objects"]), 2)
        self.assertEqual(
            scene["suppressed_detections"][0]["rule"],
            "high_overlap",
        )

    def test_original_detections_preserved(self):
        scene = self.build()
        self.assertEqual(scene["raw_objects"], self.objects)
        self.assertEqual(len(self.objects), 3)

    def test_both_obstacles_preserved(self):
        scene = self.build()
        self.assertEqual(
            {
                item["name"]
                for item in scene["object_obstacles"]
            },
            {"cup", "bottle"},
        )

    def test_unknown_object_rejected(self):

        self.objects[0]["class_name"] = "unknown"

        with self.assertRaisesRegex(
            RuntimeError, "UNCHARACTERIZED_OBJECT"
        ):
            self.build()

    def test_distinct_bowl_not_suppressed(self):

        self.objects[2]["bbox_px"] = [800, 100, 900, 200]
        self.objects[2]["position_cm"] = [60.0, 60.0]

        with self.assertRaisesRegex(
            RuntimeError, "UNCHARACTERIZED_OBJECT"
        ):
            self.build()

    def test_missing_target_rejected(self):

        with self.assertRaisesRegex(
            RuntimeError, "TARGET_NOT_UNIQUE_OR_NOT_DETECTED"
        ):
            self.build("chair")

    def test_duplicate_ids_rejected(self):

        self.objects[2]["object_id"] = 1

        with self.assertRaisesRegex(
            RuntimeError, "DUPLICATE_OBJECT_IDS"
        ):
            self.build()

    def test_invalid_position_rejected(self):

        self.objects[0]["position_cm"][0] = float("nan")

        with self.assertRaisesRegex(
            RuntimeError, "INVALID_OBJECT_POSITION"
        ):
            self.build()

    def test_outside_arena_rejected(self):

        self.objects[0]["inside_arena"] = False

        with self.assertRaisesRegex(
            RuntimeError, "OBJECT_OUTSIDE_ARENA"
        ):
            self.build()

    def test_physical_navigation_disabled(self):

        self.assertIs(
            self.build()["physical_navigation_authorized"],
            False,
        )


if __name__ == "__main__":
    unittest.main()
