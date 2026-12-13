"""Experimental V421.0.5 visual feedback.

Read-only localization access.
No physical actuation.
"""

import math
import time
from pathlib import Path

from src.navigation.physical_feedback_v421 import (
    PhysicalFeedback,
)

ROOT = Path(__file__).resolve().parents[2]

STATE_PATH = (
    ROOT / "runtime/robot_poses_experimental_v42105.json"
)

EXPECTED_HEIGHTS = {
    "0": 5.0,
    "1": 19.45,
}

EXPECTED_SIZES = {
    "0": 10.0,
    "1": 10.5,
}


class PhysicalFeedbackV42105(PhysicalFeedback):

    def read(self, after_stop_ns=None):

        state = super().read(
            after_stop_ns=after_stop_ns
        )

        if set(state["robots"]) != {"0", "1"}:
            raise RuntimeError("INVALID_ROBOT_SET")

        for rid, robot in state["robots"].items():

            if not math.isclose(
                robot["marker_height_cm"],
                EXPECTED_HEIGHTS[rid],
                abs_tol=0.001,
                rel_tol=0.0,
            ):
                raise RuntimeError(
                    f"UNEXPECTED_MARKER_HEIGHT:{rid}"
                )

            if not math.isclose(
                robot["marker_size_cm"],
                EXPECTED_SIZES[rid],
                abs_tol=0.001,
                rel_tol=0.0,
            ):
                raise RuntimeError(
                    f"UNEXPECTED_MARKER_SIZE:{rid}"
                )

            if (
                robot["position_reference"]
                != "marker_center"
            ):
                raise RuntimeError(
                    f"INVALID_POSITION_REFERENCE:{rid}"
                )

        return state


    def fresh(
        self,
        cutoff_ns,
        on_wait=None,
        timeout_s=0.4,
    ):

        if not (
            math.isfinite(timeout_s)
            and 0 < timeout_s <= 1.2
        ):
            raise ValueError("INVALID_VISUAL_WAIT_TIMEOUT")

        deadline = time.monotonic() + timeout_s

        while time.monotonic() < deadline:

            if on_wait is not None:
                on_wait()

            try:

                state = self.read(
                    after_stop_ns=cutoff_ns
                )

            except RuntimeError as error:

                if str(error) == "FRAME_ACQUIRED_BEFORE_STOP":

                    time.sleep(0.005)

                    continue

                raise

            if (
                state["sensor_timestamp_ns"] > cutoff_ns
                and state["frame_id"] > self.last_frame
            ):

                self.last_frame = state["frame_id"]

                return state

            time.sleep(0.005)

        raise RuntimeError("FRESH_FRAME_TIMEOUT")


def create_feedback_v42105(validator):

    return PhysicalFeedbackV42105(
        STATE_PATH,
        validator,
        max_sensor_age_ms=500,
    )
