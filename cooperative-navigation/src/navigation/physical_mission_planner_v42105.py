"""Experimental conservative physical mission planning.

Planning and validation only. No motor access.
"""

import json
from pathlib import Path

from src.navigation.approach_planner_v42105 import (
    evaluate_forward,
)
from src.navigation.clearance_model_v42105 import (
    ClearanceModel,
)
from src.navigation.conservative_supervisor_v42105 import (
    evaluate_candidate,
    evaluate_static,
)
from src.navigation.experimental_motion_model import (
    ExperimentalMotionModel,
)
from src.navigation.geometry_safety_v42105 import (
    Footprint,
)

ROOT = Path(__file__).resolve().parents[2]

FOLDER = (
    ROOT / "evidencias/validacao/aproximacao_v42105"
)

MAXIMUM_PULSES = {"0": 25, "1": 25}


def load(path):
    return json.loads(path.read_text())


class PhysicalMissionPlannerV42105:

    def __init__(self):

        config = load(
            ROOT
            / "config/robots/physical_geometry_v42105.json"
        )

        corridor = load(
            FOLDER / "NEW_LAYOUT_CORRIDOR_VALIDATION.json"
        )

        validation = load(
            FOLDER
            / "NEW_LAYOUT_INDEPENDENT_P4_VALIDATION.json"
        )

        if not validation["independent_static_validation_pass"]:
            raise RuntimeError("INVALID_CLEARANCE_VALIDATION")

        self.footprints = {
            rid: Footprint(
                front=robot["front_cm"],
                rear=robot["rear_cm"],
                left=robot["left_cm"],
                right=robot["right_cm"],
            )
            for rid, robot in config["robots"].items()
        }

        self.targets = {
            target["name"]: target
            for target in config["targets"].values()
        }

        self.models = {}

        for rid in ("0", "1"):

            robot = corridor["robots"][rid]
            calibration = robot["clearance_model"]

            self.models[rid] = ClearanceModel(
                slope=calibration["slope"],
                intercept=calibration["intercept"],
                minimum_y_cm=robot["P2"]["estimated"][1],
                maximum_y_cm=robot["P3"]["estimated"][1],
                validation_error_cm=validation["robots"][rid][
                    "clearance_error_cm"
                ],
            )

        self.motion = {
            "0": ExperimentalMotionModel(
                str(
                    ROOT
                    / "config/robots/motion_model_thymio_v409.json"
                )
            ),
            "1": ExperimentalMotionModel(
                str(
                    ROOT
                    / "config/robots/motion_model_keyestudio_v407.json"
                )
            ),
        }

    def validate_scene(self, state):

        poses = state["robots"]

        safety = evaluate_static(
            poses,
            self.footprints,
            self.targets,
        )

        if not safety["conservative_pass"]:
            raise RuntimeError(
                "CONSERVATIVE_GEOMETRY_INVALID:"
                + safety["dominant_constraint"]
            )

        for rid, robot in poses.items():

            if not 80 <= robot["robot_heading_deg"] <= 100:
                raise RuntimeError(
                    f"HEADING_OUTSIDE_CORRIDOR:{rid}"
                )

            if not 20 <= robot["y_cm"] <= (
                self.models[rid].maximum_y_cm
            ):
                raise RuntimeError(
                    f"LONGITUDINAL_CORRIDOR_INVALID:{rid}"
                )

            lower, upper = (
                (20.0, 30.0)
                if rid == "0"
                else (67.0, 75.0)
            )

            if not lower <= robot["x_cm"] <= upper:
                raise RuntimeError(
                    f"LATERAL_CORRIDOR_INVALID:{rid}"
                )

        return safety

    def decide(self, state, rid):

        self.validate_scene(state)

        decision = evaluate_forward(
            robot_id=rid,
            poses=state["robots"],
            motion_model=self.motion[rid],
            footprints=self.footprints,
            targets=self.targets,
            clearance_model=self.models[rid],
        )

        decision = evaluate_candidate(
            rid,
            state["robots"],
            decision,
            self.footprints,
            self.targets,
        )

        if decision["candidate_accepted"]:

            candidate = {
                **state,
                "robots": {
                    key: dict(value)
                    for key, value in state["robots"].items()
                },
            }

            candidate["robots"][rid].update(
                decision["predicted_pose"]
            )

            self.validate_scene(candidate)

        return decision

    def estimate_clearance(self, state, rid):

        y_cm = state["robots"][rid]["y_cm"]

        model = self.models[rid]

        if not model.contains(y_cm):
            return None

        return model.estimate(y_cm)

    def classify_stop(self, decision):

        reason = decision["reason"]

        if reason == "ESTIMATED_CLEARANCE_THRESHOLD_REACHED":

            clearance = decision["current_clearance_cm"]

            if clearance is not None and 8 <= clearance <= 11:
                return "ESTIMATED_TARGET_REACHED"

            raise RuntimeError("CLEARANCE_OUTSIDE_INTERVAL")

        if reason in (
            "GEOMETRIC_MARGIN",
            "CLEARANCE_THRESHOLD",
        ):
            return "CONSERVATIVE_STOP"

        raise RuntimeError(
            f"INVALID_STOP_CONDITION:{reason}"
        )
