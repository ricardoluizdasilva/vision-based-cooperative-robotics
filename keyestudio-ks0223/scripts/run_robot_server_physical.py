"""V404.11.7 - Supervised physical robot server.

Bench operation only.
Local authorization required.
TCP bound to loopback.
Remote access through authenticated SSH forwarding.
"""

import subprocess

from scripts.run_robot_server_integrated import main
from src.control.power_monitor import read_power_status


def physical_main():
    print("=" * 60)
    print("V404.11.7 - PHYSICAL ROBOT SERVER")
    print("WARNING: REAL MOTOR CONTROL")
    print("BENCH OPERATION ONLY")
    print("=" * 60)

    if read_power_status() != 0:
        print("ABORT: Abnormal power status")
        return 1

    subprocess.run(
        ["vcgencmd", "measure_temp"],
        check=True,
        timeout=1,
    )

    print("""
Mandatory conditions:

1. All four wheels suspended.
2. Robot secured on a stable support.
3. Physical power switch accessible.
4. Battery protection verified.
5. Batteries sufficiently charged.
6. USB-C power disconnected.
7. No other motor controller running.
8. Operator physically present.
9. All motors initially stopped.
""")

    confirmation = input("Type ENABLE PHYSICAL to authorize: ")

    if confirmation != "ENABLE PHYSICAL":
        print("Physical authorization denied")
        return 1

    if read_power_status() != 0:
        print("ABORT: Power status changed")
        return 1

    print("Local physical authorization granted")

    return main(physical=True)


if __name__ == "__main__":
    raise SystemExit(physical_main())
