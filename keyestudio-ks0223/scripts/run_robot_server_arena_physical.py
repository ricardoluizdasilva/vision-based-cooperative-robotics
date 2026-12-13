"""V404.13 - Supervised physical characterization."""

import argparse
import json
import socket
import subprocess

from pathlib import Path

from scripts.run_robot_server_integrated import main
from src.control.power_monitor import read_power_status


ROOT = Path(__file__).resolve().parents[1]

ACTIONS = {
    "FORWARD": (30, 30, 100),
    "TURN_LEFT": (-30, 30, 100),
    "TURN_RIGHT": (30, -30, 100),
}

CONFIRMATIONS = {
    "FORWARD": "ONE FORWARD PULSE",
    "TURN_LEFT": "ONE LEFT PULSE",
    "TURN_RIGHT": "ONE RIGHT PULSE",
}


def physical_arena_main():

    parser = argparse.ArgumentParser()

    parser.add_argument(
        "--action",
        choices=tuple(ACTIONS),
        required=True,
    )

    args = parser.parse_args()

    if socket.gethostname() != "madrlspi4robot":
        raise RuntimeError("INVALID_PHYSICAL_HOST")

    config = json.loads(
        (ROOT / "config/arena_characterization.json").read_text()
    )

    expected = {
        "navigation_authorized": False,
        "maximum_pulses": 1,
        "automatic_rearm": False,
        "automatic_retry": False,
        "operator_confirmation_required": True,
        "physical_containment_required": True,
        "physical_power_cutoff_required": True,
        "port": 18767,
    }

    for key, value in expected.items():

        if config.get(key) != value:
            raise RuntimeError(
                f"INVALID_CONFIGURATION: {key}"
            )

    action = config["actions"][args.action]

    actual = (
        action["left_duty"],
        action["right_duty"],
        action["duration_ms"],
    )

    if actual != ACTIONS[args.action]:
        raise RuntimeError("INVALID_ACTION_CONFIGURATION")

    if read_power_status() != 0:
        raise RuntimeError("ABNORMAL_POWER_STATUS")

    subprocess.run(
        ["vcgencmd", "measure_temp"],
        check=True,
        timeout=1,
    )

    print("=" * 60)
    print("V404.13 - PHYSICAL CHARACTERIZATION")
    print("ACTION:", args.action)
    print("MOTOR COMMAND:", actual)
    print("MAXIMUM PULSES: 1")
    print("AUTONOMOUS NAVIGATION DISABLED")
    print("=" * 60)

    conditions = [
        "Level test surface",
        "Physical containment in every direction",
        "No risk of falling from the surface",
        "Clear area including full rotational footprint",
        "Operator physically present",
        "Immediate access to motor power cutoff",
        "Battery protection verified",
        "Batteries sufficiently charged",
        "USB-C power disconnected",
        "No concurrent motor controllers",
        "All motors initially stopped",
        "Thymio powered off and outside movement area",
    ]

    for condition in conditions:
        print("[REQUIRED]", condition)

    expected_confirmation = CONFIRMATIONS[args.action]

    confirmation = input(
        f"\nConfirm all conditions. "
        f"Type {expected_confirmation}: "
    )

    if confirmation != expected_confirmation:

        print("AUTHORIZATION DENIED")

        return 1

    if read_power_status() != 0:
        raise RuntimeError("POWER_STATUS_CHANGED")

    return main(
        physical=True,
        arena_action=args.action,
        arena_operator_confirmed=True,
    )


if __name__ == "__main__":

    raise SystemExit(physical_arena_main())
