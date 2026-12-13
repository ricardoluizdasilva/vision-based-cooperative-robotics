"""Distributed multi-action transport test.

Live camera observations and simulated remote GPIO.
"""

import json
import math
import socket
import time
import uuid
from pathlib import Path


RUNTIME = Path(
    "runtime/robot_poses_operational_v421.json"
)


def boottime_ns():

    return time.clock_gettime_ns(
        time.CLOCK_BOOTTIME
    )


def require(condition, reason):

    if not condition:
        raise RuntimeError(reason)


def main():

    session = None
    last_frame = 0

    with socket.create_connection(
        ("127.0.0.1", 18770),
        timeout=1,
    ) as connection:

        connection.settimeout(0.4)

        with connection.makefile("rb") as stream:

            def send(command, **payload):

                request_id = uuid.uuid4().hex

                request = {
                    "command": command,
                    "request_id": request_id,
                    **payload,
                }

                connection.sendall(
                    (
                        json.dumps(
                            request,
                            allow_nan=False,
                        )
                        + "\n"
                    ).encode()
                )

                raw = stream.readline(4097)

                require(
                    raw
                    and len(raw) <= 4096
                    and raw.endswith(b"\n"),
                    "INVALID_RESPONSE",
                )

                response = json.loads(raw)

                require(
                    response["status"] == "ACK"
                    and response["request_id"] == request_id
                    and response["physical_commands_sent"] == 0
                    and response["navigation_authorized"] is False,
                    "RESPONSE_REJECTED",
                )

                return response["payload"]

            def observation(after_ns):

                nonlocal session, last_frame

                deadline = time.monotonic() + 0.35

                while time.monotonic() < deadline:

                    state = json.loads(
                        RUNTIME.read_text()
                    )

                    require(
                        state["localization_valid"] is True,
                        "LOCALIZATION_INVALID",
                    )

                    require(
                        set(state["robots"]) == {"0", "1"},
                        "ROBOT_MISSING",
                    )

                    require(
                        {10, 11, 12, 13}.issubset(
                            state["fixed_references"]
                        ),
                        "REFERENCE_MISSING",
                    )

                    if session is None:
                        session = state["session"]

                    require(
                        state["session"] == session,
                        "SESSION_CHANGED",
                    )

                    sensor = state["sensor_timestamp_ns"]

                    age = (
                        boottime_ns() - sensor
                    ) / 1e6

                    if (
                        sensor > after_ns
                        and state["frame_id"] > last_frame
                        and 0 <= age < 450
                    ):

                        last_frame = state["frame_id"]

                        return state

                    time.sleep(0.005)

                raise RuntimeError(
                    "FRESH_OBSERVATION_TIMEOUT"
                )

            try:

                send("HEARTBEAT")

                for index in range(3):

                    grant = send("CHALLENGE")
                    challenge_received = boottime_ns()

                    before = observation(
                        challenge_received
                    )

                    command_id = uuid.uuid4().hex

                    result = send(
                        "ACTION",
                        nonce=grant["nonce"],
                        command_id=command_id,
                        action="FORWARD",
                        visual_session=session,
                        frame_id=before["frame_id"],
                        perception_valid=True,
                    )

                    require(
                        result["simulated"] is True
                        and result["software_stopped"] is True
                        and result["disarmed"] is True
                        and result["command_id"] == command_id,
                        "STOP_UNCONFIRMED",
                    )

                    stop_received = boottime_ns()

                    after = observation(stop_received)

                    for rid in ("0", "1"):

                        a = before["robots"][rid]
                        b = after["robots"][rid]

                        distance = math.hypot(
                            b["x_cm"] - a["x_cm"],
                            b["y_cm"] - a["y_cm"],
                        )

                        angle = abs(
                            (
                                b["robot_heading_deg"]
                                - a["robot_heading_deg"]
                                + 180
                            ) % 360 - 180
                        )

                        require(
                            distance <= 0.5
                            and angle <= 3,
                            "UNEXPECTED_PHYSICAL_MOVEMENT",
                        )

                    verified = send(
                        "VERIFY",
                        command_id=command_id,
                        visual_session=session,
                        frame_id=after["frame_id"],
                        visual_stop_verified=True,
                    )

                    print(
                        "ACTION:", index + 1,
                        "| BEFORE FRAME:",
                        before["frame_id"],
                        "| AFTER FRAME:",
                        after["frame_id"],
                        "| COMPLETED:",
                        verified["completed_pulses"],
                        "| PASS",
                        flush=True,
                    )

                    send("HEARTBEAT")

                final = send("COMPLETE")

                require(
                    final["state"] == "COMPLETED"
                    and final["completed_pulses"] == 3,
                    "INCOMPLETE_TEST",
                )

                print("\nDISTRIBUTED TRANSPORT: PASS")
                print("COMPLETED ACTIONS: 3")
                print("LIVE VISUAL FEEDBACK: PASS")
                print("PHYSICAL COMMANDS SENT: 0")
                print("STEP 333: PASS")

            except BaseException:

                try:
                    send("STOP")
                except Exception:
                    pass

                raise


if __name__ == "__main__":
    main()
