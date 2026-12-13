"""EXP65F integrated live preflight.

Camera-only acquisition.
No motor controller or TCP connection.
Physical execution remains disabled.
"""

import hashlib
import json
from datetime import datetime
from pathlib import Path

import run_cooperative_two_pulse_trial_v422 as c

from planner_exp65f_physical_candidate import (
    PhysicalDecisionCandidate,
)

from execution_exp65f_candidate_v422 import (
    validate_execution_request,
    PHYSICAL_EXECUTION_ENABLED,
)

from src.navigation.physical_feedback_exp65f_v422 import (
    verify_post_stop_stability,
)

ROOT = Path(__file__).resolve().parents[1]
EVIDENCE = ROOT / "evidencias/seguranca/v422"

SOURCES = {
    "scripts/planner_exp65f_physical_candidate.py":
        "98a713d756c75adadec6bcc7b7e87e78515bc7c8f1fca60fa0af890fed8756dc",
    "scripts/execution_exp65f_candidate_v422.py":
        "a9813dbdd9da97c6d0ec3c7b3c7f67d0dacb34fe573775dc4bd9eb63087d7997",
    "src/navigation/physical_feedback_exp65f_v422.py":
        "76399ade53af8a186eb622c50cd5b8f2d1865b0a7cedd89e5e4e95b0a85ef23d",
    "scripts/run_cooperative_two_pulse_trial_v422.py":
        "9d5fe96c3137c1ae66ebcb4ee255aa00a39f35964cba8a345ba7917e428d5d55",
    "scripts/planner_exp65e_simulated.py":
        "5403d48de38c11aa8944700d6dccb00e1a676a4354dd3b84f8c79fd261130b0a",
}


def main():
    c.require(
        PHYSICAL_EXECUTION_ENABLED is False,
        "PHYSICAL_EXECUTION_NOT_DISABLED",
    )

    for name, sha in SOURCES.items():
        c.require(
            c.digest(ROOT / name) == sha,
            "SOURCE_CHANGED:" + name,
        )

    ipc, _, _, _, _, _, _, sources = c.prepare()

    integrated = ipc.verified(
        EVIDENCE /
        "exp64d2_integrated_simulated_20261212_205634_277779/summary.json",
        "ca7e4bec496aec22625d83cf3a71c2f8d47c028b576a3c8237bb107638088ebd",
    )

    planner = PhysicalDecisionCandidate(
        ROOT, integrated
    )

    c.require(
        input(
            "Both motor supplies OFF; "
            "no physical server; fixed scene unchanged. "
            "Type READY: "
        ) == "READY",
        "OPERATOR_CONFIRMATION_REQUIRED",
    )

    stamp = datetime.now().strftime(
        "%Y%m%d_%H%M%S_%f"
    )

    folder = EVIDENCE / (
        "exp63dc_exp65f_preflight_" + stamp
    )

    folder.mkdir(mode=0o700)

    report = {
        "experiment": "EXP65F_LIVE_PREFLIGHT",
        "result": "FAIL",
        "sources": {**sources, **SOURCES},
        "rows": [],
        "decisions": [],
        "physical_commands_sent": 0,
        "navigation_authorized": False,
        "physical_motion_authorized": False,
        "physical_execution_enabled": False,
        "uncertainty_bound_certified": False,
        "continuous_corridor_validated": False,
        "cleanup_completed": False,
        "error": None,
    }

    cam = c.CameraSession(
        ipc, folder, 3, report
    )

    try:
        cam.start()

        a = cam.read(c.clock())

        b = cam.read(
            a["sensor_timestamp_ns"] + c.PAIR_NS
        )

        report["initial_stability"] = (
            verify_post_stop_stability(a, b)
        )

        row = cam.read(c.clock())

        report["final_stability"] = (
            verify_post_stop_stability(b, row)
        )

        for rid in ("0", "1"):

            decision = planner.evaluate(
                row, rid, attempts=0
            )

            record = {
                "robot_id": rid,
                "decision": decision,
            }

            report["decisions"].append(record)

            c.require(
                decision["candidate_accepted"] is True
                and decision["safety_accepted"] is True,
                "PREFLIGHT_DECISION_REJECTED:" + rid,
            )

            request = validate_execution_request(
                decision,
                rid,
                row["sensor_timestamp_ns"],
                c.clock(),
            )

            record["execution_request"] = request

            c.require(
                request["execution_enabled"] is False,
                "UNEXPECTED_EXECUTION_PERMISSION",
            )

            print(
                "ROBOT:", rid,
                "| ACTION:", request["action"],
                "| RESERVE MS:",
                round(request["remaining_ms"], 3),
                "| PREFLIGHT: PASS",
                flush=True,
            )

        cam.finish()

        report["result"] = "PASS"

    except BaseException as exc:
        report["error"] = repr(exc)

    finally:
        try:
            cam.close()
            report["cleanup_completed"] = True
        except BaseException as exc:
            report["cleanup_error"] = repr(exc)
            report["result"] = "FAIL"

        output = folder / "summary.json"

        with output.open("x") as f:
            json.dump(
                report, f, indent=2, allow_nan=False
            )

        print(json.dumps({
            "result": report["result"],
            "frames": len(report["rows"]),
            "decisions": len(report["decisions"]),
            "cleanup_completed":
                report["cleanup_completed"],
            "error": report["error"],
            "physical_commands_sent": 0,
            "navigation_authorized": False,
        }, indent=2))

        print("REPORT:", output)
        print("SHA256:", c.digest(output))

    return int(report["result"] != "PASS")


if __name__ == "__main__":
    raise SystemExit(main())
