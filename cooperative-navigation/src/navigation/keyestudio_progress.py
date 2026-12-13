"""V418.10.3 - Supervised navigation progress.

Read-only evaluation of completed physical trials.
Does not authorize or transmit motor commands.
"""

import math


def evaluate_progress(report, goal, target):

    if report.get("result") != "MEASUREMENT_COMPLETED":
        raise RuntimeError("PHYSICAL_TRIAL_FAILED")

    if report.get("physical_commands_sent") != 1:
        raise RuntimeError("INVALID_PULSE_COUNT")

    if report.get("physical_move_acknowledged") is not True:
        raise RuntimeError("MOVEMENT_NOT_ACKNOWLEDGED")

    final = report["final_status"]

    if not (
        final["state"] == "DISARMED"
        and final["stop_pending"] is False
        and final["permanent_fault"] is None
        and final["power_monitor"]["healthy"] is True
        and final["power_monitor"]["last_flags"] == "0x0"
        and final["arena_policy"]["terminal"] is True
        and final["arena_policy"]["pulse_consumed"] is True
    ):
        raise RuntimeError("UNSAFE_FINAL_STATE")

    before = report["before"]["poses"]["1"]
    after = report["after"]["poses"]["1"]

    start = (
        float(before["x_cm"]),
        float(before["y_cm"]),
    )

    end = (
        float(after["x_cm"]),
        float(after["y_cm"]),
    )

    heading = float(after["heading_deg"])

    if not all(map(math.isfinite, (*start, *end, heading, *goal, *target))):
        raise RuntimeError("INVALID_GEOMETRY")

    previous_distance = math.dist(start, goal)
    current_distance = math.dist(end, goal)

    bearing = math.degrees(
        math.atan2(
            target[1] - end[1],
            target[0] - end[0],
        )
    ) % 360

    alignment_error = (
        bearing - heading + 180
    ) % 360 - 180

    return {
        "version": "V418.10.3",
        "action": report["action"],
        "previous_position_cm": start,
        "current_position_cm": end,
        "current_heading_deg": heading,
        "previous_goal_distance_cm": previous_distance,
        "current_goal_distance_cm": current_distance,
        "progress_cm": previous_distance - current_distance,
        "observed_displacement_cm": math.dist(start, end),
        "object_distance_cm": math.dist(end, target),
        "object_alignment_error_deg": alignment_error,
        "goal_reached_in_model": current_distance <= 2.0,
        "object_aligned_in_model": abs(alignment_error) <= 5.0,
        "software_stop_confirmed": True,
        "mechanical_stop_independently_verified": False,
        "physical_motion_authorized": False,
        "navigation_authorized": False,
    }
