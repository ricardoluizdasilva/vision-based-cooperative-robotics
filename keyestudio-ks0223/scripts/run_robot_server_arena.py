"""V404.12 - Arena characterization simulation."""

import argparse

from scripts.run_robot_server_integrated import main


def arena_main():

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

    print("=" * 60)
    print("V404.12 - ARENA CHARACTERIZATION")
    print("Action:", args.action)
    print("SIMULATION ONLY")
    print("PHYSICAL GPIO DISABLED")
    print("=" * 60)

    return main(
        physical=False,
        arena_action=args.action,
    )


if __name__ == "__main__":

    raise SystemExit(arena_main())
