"""V409.1 - Supervised single-pulse Thymio characterization."""

import argparse

from contextlib import ExitStack
import json
import math
import sys
import time

from pathlib import Path
from datetime import datetime

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from src.execution.thymio_physical import (
    ThymioPhysicalAdapter,
)

from src.execution.action_mapper import prepare_command

from src.navigation.incremental_controller import Action

from src.navigation.characterization_v421 import (
    VisualCharacterizer,
    calculate_motion,
)

from src.safety.validators import SafetyValidator
from src.safety.sensor_freshness import boottime_ns


from src.execution.thymio_telemetry_capture import (
    TelemetryCapture,
)


def require(condition, reason):

    if not condition:
        raise RuntimeError(reason)


def load(path):

    return json.loads((ROOT / path).read_text())


def main():

    parser = argparse.ArgumentParser()

    parser.add_argument(
        "--action",
        required=True,
        choices=[
            "FORWARD",
            "TURN_LEFT",
            "TURN_RIGHT",
        ],
    )

    args = parser.parse_args()

    confirmations = {
        "FORWARD": "ONE THYMIO FORWARD",
        "TURN_LEFT": "ONE THYMIO LEFT",
        "TURN_RIGHT": "ONE THYMIO RIGHT",
    }

    print("=" * 65)
    print("EXP32 - THYMIO PHYSICAL CHARACTERIZATION")
    print("ACTION:", args.action)
    print("SINGLE LOCAL PULSE: 500 ms")
    print("AUTONOMOUS NAVIGATION DISABLED")
    print("=" * 65)

    print("MANDATORY CONDITIONS:")
    print("- Physical containment in every direction")
    print("- Clear movement and rotation area")
    print("- Keyestudio motors powered off")
    print("- Thymio emergency power cutoff accessible")
    print("- Operator physically present")
    print("- No concurrent robot controllers")
    print("- Both robots initially stationary")

    confirmation = input(
        f"Type {confirmations[args.action]}: "
    )

    if confirmation != confirmations[args.action]:

        raise SystemExit("TRIAL_CANCELLED")

    safety = load("config/safety/safety_v421_simulation.json")
    planner = load("config/planning/planner_v406.json")

    validator = SafetyValidator(safety, planner)

    characterizer = VisualCharacterizer(
        ROOT / "runtime/robot_poses_operational_v421.json",
        validator,
        max_sensor_age_ms=500,
    )

    adapter = ThymioPhysicalAdapter()
    capture = TelemetryCapture()

    command = prepare_command(
        "0",
        Action(args.action),
    )

    report = {
        "version": "V409.9",
        "experiment": "EXP32",
        "robot_id": "0",
        "action": args.action,
        "duration_ms": command.duration_ms,
        "motor_left": command.left,
        "motor_right": command.right,
        "physical_move_attempts": 0,
        "physical_move_confirmed": False,
        "navigation_authorized": False,
        "continuous_visual_monitoring": False,
        "result": "FAIL",
    }

    try:

        capture.install()

        print("CONNECTING THYMIO")

        initial = adapter.connect()

        require(
            initial["stopped"] is True,
            "INITIAL_STOP_NOT_CONFIRMED",
        )

        require(
            initial["executor_loaded"] is True,
            "WATCHDOG_NOT_LOADED",
        )

        report["initial_status"] = initial

        print("COLLECTING INITIAL POSES")

        before = characterizer.collect(
            samples=10,
            timeout_s=10,
            on_wait=adapter.status,
        )

        report["before"] = before

        current = characterizer.read()

        for robot_id in ("0", "1"):

            observed = current["robots"][robot_id]
            reference = before["poses"][robot_id]

            distance = math.hypot(
                observed["x_cm"] - reference["x_cm"],
                observed["y_cm"] - reference["y_cm"],
            )

            angular_change = (
                observed["robot_heading_deg"]
                - reference["heading_deg"]
                + 180
            ) % 360 - 180

            require(
                distance <= 0.5,
                "UNEXPECTED_PRE_MOTION_DISPLACEMENT",
            )

            require(
                abs(angular_change) <= 3,
                "UNEXPECTED_PRE_MOTION_ROTATION",
            )

        require(
            command.duration_ms == 500,
            "INVALID_PULSE_DURATION",
        )

        # Extra experimental clearance.
        # Not a certified physical motion bound.

        thymio = current["robots"]["0"]
        keyestudio = current["robots"]["1"]

        radius = validator.radii["0"]

        boundary_clearance = min(
            thymio["x_cm"] - radius,
            100 - thymio["x_cm"] - radius,
            thymio["y_cm"] - radius,
            130 - thymio["y_cm"] - radius,
        )

        separation = math.hypot(
            thymio["x_cm"] - keyestudio["x_cm"],
            thymio["y_cm"] - keyestudio["y_cm"],
        )

        required_separation = (
            validator.radii["0"]
            + validator.radii["1"]
        )

        require(
            boundary_clearance >= 5,
            "INSUFFICIENT_BOUNDARY_CLEARANCE",
        )

        require(
            separation >= required_separation + 5,
            "INSUFFICIENT_ROBOT_CLEARANCE",
        )

        report["initial_boundary_clearance_cm"] = (
            boundary_clearance
        )

        report["initial_robot_separation_cm"] = (
            separation
        )

        # Convert remaining sensor validity into
        # the monotonic deadline used by V308.

        remaining_ns = (
            current["sensor_timestamp_ns"]
            + 500_000_000
            - boottime_ns()
        )

        require(
            remaining_ns > 0,
            "STALE_SENSOR_FRAME",
        )

        deadline = (
            time.monotonic()
            + remaining_ns / 1e9
        )

        print("EXECUTING SINGLE LOCAL PULSE")

        report["physical_move_attempts"] += 1

        movement = adapter.controller.impulso(
            command.left,
            command.right,
            command.duration_ms / 1000,
            deadline=deadline,
        )

        report["movement"] = movement

        done = capture.find_done(
            movement["sequence"]
        )

        report["done_event"] = done

        require(
            movement["ack_received"] is True,
            "ACK_NOT_CONFIRMED",
        )

        require(
            movement["done_received"] is True,
            "DONE_NOT_CONFIRMED",
        )

        final = adapter.status()

        require(
            final["stopped"] is True,
            "FINAL_STOP_NOT_CONFIRMED",
        )

        # Additional confirmation after the original
        # V308 stabilization and strict zero-speed check.

        boundary_ns = time.monotonic_ns()

        report["fresh_stop_confirmation"] = (
            capture.confirm_stationary(
                boundary_ns,
                adapter.status,
            )
        )

        stop_confirmed_ns = boottime_ns()

        report["physical_move_confirmed"] = True
        report["final_status"] = final

        report["stop_confirmed_boottime_ns"] = (
            stop_confirmed_ns
        )

        print("COLLECTING POST-STOP POSES")

        after = characterizer.collect(
            samples=10,
            after_stop_ns=stop_confirmed_ns,
            timeout_s=10,
            on_wait=adapter.status,
        )

        report["after"] = after

        report["motion_metrics"] = {
            robot_id: calculate_motion(
                before["poses"][robot_id],
                after["poses"][robot_id],
                command.duration_ms,
            )
            for robot_id in ("0", "1")
        }

        print("MOTION METRICS:")

        print(json.dumps(
            report["motion_metrics"],
            indent=2,
        ))

        report["result"] = "MEASUREMENT_COMPLETED"

    except BaseException as error:

        report["error"] = str(error)

        print("ERROR:", error)

    finally:

        try:

            adapter.close()

            report["session_closed"] = True

        except BaseException as error:

            report["session_closed"] = False
            report["cleanup_error"] = str(error)
            report["result"] = "FAIL"

            print("STOP OR CLEANUP UNCONFIRMED")
            print("SWITCH OFF THYMIO PHYSICALLY")

        capture.close()

        report["telemetry_records"] = (
            capture.bridge.records
        )

        report["aseba_events"] = capture.events

        stamp = datetime.now().strftime(
            "%Y%m%d_%H%M%S_%f"
        )

        output = (
            ROOT
            / "evidencias/seguranca/metricas"
            / f"EXP32_V4099_THYMIO_{args.action}_{stamp}.json"
        )

        output.write_text(
            json.dumps(report, indent=2, allow_nan=False)
            + "\n"
        )

        print("\n" + "=" * 65)
        print("RESULT:", report["result"])
        print(
            "PHYSICAL MOVE ATTEMPTS:",
            report["physical_move_attempts"],
        )
        print("NAVIGATION AUTHORIZED: FALSE")
        print("REPORT:", output)

    return (
        0
        if report["result"] == "MEASUREMENT_COMPLETED"
        else 1
    )


if __name__ == "__main__":
    raise SystemExit(main())
