"""EXP65F execution contract.

Read-only candidate.
Physical execution is deliberately disabled.
"""

from types import MappingProxyType

THYMIO_ACTIONS = MappingProxyType({
    "FORWARD": (100, 100, 500),
    "TURN_LEFT": (-100, 100, 500),
    "TURN_RIGHT": (100, -100, 500),
})

KEYESTUDIO_ACTIONS = MappingProxyType({
    "FORWARD": (30, 30, 100),
    "TURN_LEFT": (-30, 30, 100),
    "TURN_RIGHT": (30, -30, 100),
})

TTL_NS = 500_000_000
MIN_DISPATCH_RESERVE_NS = 50_000_000

PHYSICAL_EXECUTION_ENABLED = False


def require(condition, reason):
    if not condition:
        raise RuntimeError(reason)


def action_parameters(robot_id, action):
    require(
        robot_id in ("0", "1"),
        "INVALID_ROBOT",
    )

    actions = (
        THYMIO_ACTIONS
        if robot_id == "0"
        else KEYESTUDIO_ACTIONS
    )

    require(
        action in actions,
        "INVALID_ACTION",
    )

    left, right, duration = actions[action]

    return {
        "robot_id": robot_id,
        "action": action,
        "left": left,
        "right": right,
        "duration_ms": duration,
        "physical_motion_authorized": False,
    }


def validate_execution_request(
    decision, robot_id, sensor_ns, now_ns
):
    require(
        robot_id in ("0", "1"),
        "INVALID_ROBOT",
    )

    require(
        decision["robot_id"] == robot_id,
        "ROBOT_BINDING_MISMATCH",
    )

    require(
        decision["candidate_accepted"] is True,
        "CANDIDATE_REJECTED",
    )

    require(
        decision["safety_accepted"] is True,
        "SUPERVISOR_REJECTED",
    )

    proposed = decision.get("proposed_action")

    require(
        proposed in ("FORWARD", "TURN_LEFT", "TURN_RIGHT"),
        "INVALID_ACTION",
    )

    expected_reason = (
        "PREFLIGHT_ONLY"
        if proposed == "FORWARD"
        else "ROTATION_PREFLIGHT_ONLY"
    )

    require(
        decision["reason"] == expected_reason,
        "INVALID_DECISION_STATE",
    )

    if proposed != "FORWARD":

        evaluation = decision["rotation_evaluation"]

        require(
            evaluation["robot_id"] == robot_id
            and evaluation["proposed_action"] == proposed
            and evaluation["candidate_accepted"] is True
            and evaluation["conservative_pass"] is True
            and evaluation["action"] == "STOP"
            and evaluation["physical_motion_authorized"] is False
            and evaluation["navigation_authorized"] is False
            and evaluation["rotation_sweep_certified"] is False,
            "INVALID_ROTATION_EVALUATION",
        )

    require(
        decision["action"] == "STOP"
        and decision["physical_motion_authorized"] is False
        and decision["navigation_authorized"] is False,
        "INVALID_AUTHORIZATION_STATE",
    )

    require(
        type(sensor_ns) is int
        and type(now_ns) is int
        and 0 <= sensor_ns <= now_ns,
        "INVALID_SENSOR_TIMESTAMP",
    )

    remaining = sensor_ns + TTL_NS - now_ns

    require(
        remaining >= MIN_DISPATCH_RESERVE_NS,
        "INSUFFICIENT_DISPATCH_RESERVE",
    )

    action = decision["proposed_action"]

    require(
        decision["candidate"]["action"] == action,
        "ACTION_BINDING_MISMATCH",
    )

    parameters = action_parameters(
        robot_id, action
    )

    return {
        **parameters,
        "remaining_ns": remaining,
        "remaining_ms": remaining / 1e6,
        "execution_enabled": False,
    }


def execute_thymio(*args, **kwargs):
    raise RuntimeError(
        "PHYSICAL_EXECUTION_DISABLED"
    )


def execute_keyestudio(*args, **kwargs):
    raise RuntimeError(
        "PHYSICAL_EXECUTION_DISABLED"
    )
