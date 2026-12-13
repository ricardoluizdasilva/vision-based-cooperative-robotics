"""EXP51 - Distributed supervised navigation simulation."""

import json
import time
import statistics

from datetime import datetime

from scripts.testar_bancada_remota_sim_v4119 import (
    Client,
    require,
    ROOT,
)


ACTIONS = (
    ("TURN_RIGHT", 30, -30),
    ("TURN_RIGHT", 30, -30),
    ("FORWARD", 30, 30),
)


class SupervisedClient(Client):

    def connect(self):

        import socket

        self.connection = socket.create_connection(
            ("127.0.0.1", 18779),
            timeout=0.3,
        )

        self.connection.settimeout(0.3)

        self.connection.setsockopt(
            socket.IPPROTO_TCP,
            socket.TCP_NODELAY,
            1,
        )

        self.stream = self.connection.makefile("rb")


def validate(state):

    require(
        state["simulated"] is True
        and state["physical_motion_enabled"] is False
        and state["navigation_authorized"] is False,
        "PHYSICAL_EXECUTOR_FORBIDDEN",
    )

    executor = state["executor"]
    policy = state["policy"]
    supervisor = state["supervisor"]

    require(
        executor["healthy"] is True,
        "EXECUTOR_UNHEALTHY",
    )

    require(
        executor["simulated"] is True,
        "INVALID_EXECUTOR_MODE",
    )

    require(
        policy["state"] != "FAULT",
        policy.get("fault_reason")
        or "POLICY_FAULT",
    )

    require(
        supervisor["running"]
        or policy["state"] == "COMPLETED",
        "SUPERVISOR_UNAVAILABLE",
    )

    return executor, policy, supervisor


def wait_for(client, predicate, timeout):

    deadline = time.monotonic() + timeout

    while time.monotonic() < deadline:

        state = client.request("STATUS")

        executor, policy, supervisor = validate(
            state
        )

        if predicate(executor, policy):
            return state

        require(
            policy["state"] != "COMPLETED",
            "UNEXPECTED_COMPLETION",
        )

        client.request("HEARTBEAT")

        time.sleep(0.025)

    raise RuntimeError("WAIT_TIMEOUT")


def main():

    client = SupervisedClient()

    report = {
        "version": "V418.8.4",
        "experiment": "EXP51",
        "simulation_only": True,
        "physical_commands_sent": 0,
        "navigation_authorized": False,
        "completed_pulses": [],
        "result": "FAIL",
    }

    verified_simulation = False

    try:

        client.connect()

        initial = client.request("STATUS")

        executor, policy, _ = validate(initial)

        require(
            executor["state"] == "DISARMED"
            and policy["state"] == "DISARMED"
            and policy["completed_pulses"] == 0,
            "INVALID_INITIAL_STATE",
        )

        verified_simulation = True

        client.request("HEARTBEAT")

        for index, (action, left, right) in enumerate(
            ACTIONS, 1
        ):

            cid = f"bench-{index}"

            print(
                f"WAITING FOR LOCAL AUTHORIZATION: "
                f"{index}/3 {action}",
                flush=True,
            )

            wait_for(
                client,
                lambda e, p: (
                    e["state"] == "DISARMED"
                    and p["state"] == "AUTHORIZED"
                    and p["completed_pulses"] == index - 1
                ),
                timeout=120,
            )

            started = time.monotonic_ns()

            client.request(
                "MOVE",
                {
                    "left": left,
                    "right": right,
                    "duration_ms": 100,
                },
                cid=cid,
            )

            stopped = wait_for(
                client,
                lambda e, p: (
                    e["state"] == "DISARMED"
                    and e["stopped"] is True
                    and e["stop_pending"] is False
                    and p["state"] in {
                        "VERIFY_PENDING",
                        "DISARMED",
                        "COMPLETED",
                    }
                ),
                timeout=0.4,
            )

            elapsed_ms = (
                time.monotonic_ns() - started
            ) / 1e6

            print(
                "SOFTWARE STOP AND DISARM:",
                f"{elapsed_ms:.3f} ms",
                flush=True,
            )

            print(
                "WAITING FOR LOCAL VERIFICATION",
                flush=True,
            )

            wait_for(
                client,
                lambda e, p: (
                    e["state"] == "DISARMED"
                    and p["completed_pulses"] == index
                    and p["state"] in {
                        "DISARMED",
                        "AUTHORIZED",
                        "COMPLETED",
                    }
                ),
                timeout=120,
            )

            report["completed_pulses"].append({
                "index": index,
                "command_id": cid,
                "action": action,
                "software_stop_confirmed": True,
                "disarm_confirmed": True,
                "local_verification_received": True,
                "elapsed_ms": elapsed_ms,
            })

            print(f"PULSE {index}/3: PASS")

        final = client.request("STATUS")

        executor, policy, supervisor = validate(final)

        require(
            executor["state"] == "DISARMED"
            and executor["stopped"] is True
            and executor["stop_pending"] is False
            and policy["state"] == "COMPLETED"
            and policy["completed_pulses"] == 3,
            "INVALID_FINAL_STATE",
        )

        report["final_status"] = final
        report["result"] = "PASS"

    except Exception as error:

        report["error"] = str(error)

        print("ERROR:", error)

        if verified_simulation:

            try:
                client.request("STOP")
            except Exception as stop_error:
                report["stop_error"] = str(stop_error)

    finally:

        client.close()

    report["requests"] = client.requests

    rtts = [
        item["rtt_ms"]
        for item in client.requests
    ]

    report["mean_rtt_ms"] = (
        statistics.mean(rtts) if rtts else None
    )

    report["max_rtt_ms"] = (
        max(rtts) if rtts else None
    )

    stamp = datetime.now().strftime(
        "%Y%m%d_%H%M%S_%f"
    )

    output = (
        ROOT / "evidencias/seguranca/metricas"
        / f"EXP51_NAVIGATION_SUPERVISED_SIM_{stamp}.json"
    )

    output.parent.mkdir(
        parents=True,
        exist_ok=True,
    )

    output.write_text(
        json.dumps(
            report,
            indent=2,
            allow_nan=False,
        ) + "\n"
    )

    print("=" * 65)
    print("RESULT:", report["result"])
    print("COMPLETED PULSES:", len(report["completed_pulses"]))
    print("TCP REQUESTS:", len(client.requests))
    print("MEAN RTT MS:", report["mean_rtt_ms"])
    print("MAX RTT MS:", report["max_rtt_ms"])
    print("PHYSICAL COMMANDS SENT: 0")
    print("REPORT:", output)

    return 0 if report["result"] == "PASS" else 1


if __name__ == "__main__":
    raise SystemExit(main())
