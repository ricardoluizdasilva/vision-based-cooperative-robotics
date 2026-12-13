"""V422 offline readiness diagnostic. No physical actuation."""

import hashlib
import json
import subprocess
import sys
from pathlib import Path
from datetime import datetime

ROOT = Path(__file__).resolve().parents[1]

EVIDENCE = (
    ROOT / "evidencias/calibracao/v422"
    / "elevated_planes_revalidation"
)

REPLAY = (
    EVIDENCE
    / "offline_replay_v422_20261211_001259_593018.json"
)

EXPECTED_REPLAY_HASH = (
    "a6339259ced7b02ebc05728937368e37e6"
    "f355d1d7cd719449c279efc2a0a6a8"
)

EXPECTED_HASHES = {
    "src/navigation/localization_v422.py":
        "41084fdea132151c16dd413922fe9cdc801d200ccaf6af894697180de9c2327e",
    "src/navigation/conservative_supervisor_v422.py":
        "91974e04ceefa58ea86c4c64d3b2786a2d4aadc3cc720904786830f489a0b7e6",
    "tests/test_localization_v422.py":
        "015be5c035f43a5286227d5c004599a21747870c0d590d9c801fad8eb614ad18",
    "tests/test_conservative_supervisor_v422.py":
        "ae80d79e6fdcb00813e9c1e7563a59dae89efdc0bba11ff3625a0c2d9804ad03",
    "scripts/replay_localizacao_v422.py":
        "3d54f03d5960015028c6a0c697524b2748694a5ac84ca4a187b80909dad08133",
}


def sha256(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def run_tests(pattern):
    result = subprocess.run(
        [
            sys.executable,
            "-m", "unittest", "discover",
            "-s", "tests",
            "-p", pattern,
            "-v",
        ],
        cwd=ROOT,
        capture_output=True,
        text=True,
    )

    return {
        "pass": result.returncode == 0,
        "returncode": result.returncode,
        "output": result.stdout + result.stderr,
    }


def main():
    report = {
        "experiment": "V422_PREFLIGHT",
        "step": "355.75.4",
        "checks": {},
        "physical_blockers": [],
        "simulation_authorized": False,
        "physical_motion_authorized": False,
        "navigation_authorized": False,
        "physical_commands_sent": 0,
    }

    checks = report["checks"]
    blockers = report["physical_blockers"]

    print("========== V422 PREFLIGHT ==========")

    try:
        # Verify installed experimental modules.

        checks["module_integrity"] = all(
            sha256(ROOT / name) == digest
            for name, digest in EXPECTED_HASHES.items()
        )

        checks["replay_integrity"] = (
            sha256(REPLAY) == EXPECTED_REPLAY_HASH
        )

        if not all(checks.values()):
            raise RuntimeError("INTEGRITY_CHECK_FAILED")

        # Verify the historical Git baseline.

        head = subprocess.check_output(
            ["git", "rev-parse", "HEAD"],
            cwd=ROOT,
            text=True,
        ).strip()

        baseline = subprocess.check_output(
            ["git", "rev-parse", "V421.0.4^{commit}"],
            cwd=ROOT,
            text=True,
        ).strip()

        checks["baseline_preserved"] = head == baseline

        report["git_head"] = head
        report["git_baseline"] = baseline

        # Automatic regression tests.

        report["tests"] = {
            "localization": run_tests(
                "test_localization_v422.py"
            ),
            "supervisor": run_tests(
                "test_conservative_supervisor_v422.py"
            ),
        }

        for name, result in report["tests"].items():
            checks[f"tests_{name}"] = result["pass"]

        replay = json.loads(REPLAY.read_text())

        checks["offline_replay"] = (
            replay["replay_pass"] is True
            and len(replay["frames"]) == 40
            and replay["navigation_authorized"] is False
            and replay["physical_commands_sent"] == 0
        )

        checks["experimental_geometry"] = (
            replay["experimental_geometry_failed_frames"] == 0
        )

        report["localization_metrics"] = replay["summary"]

        # These checks must remain separate from
        # readiness for offline simulation.

        if replay["historical_alert_frames"] > 0:
            blockers.append("HISTORICAL_BASELINE_DRIFT")

        for rid, robot in replay["summary"].items():
            if robot["marker_size_failed_frames"] > 0:
                blockers.append(f"MARKER_SIZE_LIMIT:{rid}")

        blockers.extend([
            "OPERATIONAL_COVERAGE_NOT_VALIDATED",
            "LOCALIZATION_UNCERTAINTY_NOT_CERTIFIED",
            "CLEARANCE_MODEL_NOT_REVALIDATED",
            "MARKER_OFFSETS_NOT_FULLY_VALIDATED",
            "PHYSICAL_STOPPING_BOUND_NOT_CERTIFIED",
            "LIVE_LOCALIZATION_NOT_VALIDATED",
            "COOPERATIVE_SIMULATION_PENDING",
        ])

        report["simulation_authorized"] = all(
            checks.values()
        )

    except Exception as error:
        report["error"] = repr(error)
        report["simulation_authorized"] = False
        blockers.append("PREFLIGHT_ERROR")

    print("\n========== OFFLINE CHECKS ==========")

    for name, passed in checks.items():
        print(
            name.upper(),
            "|", "PASS" if passed else "FAIL",
        )

    print("\n========== PHYSICAL BLOCKERS ==========")

    for blocker in blockers:
        print("BLOCKER:", blocker)

    report["simulation_status"] = (
        "GO"
        if report["simulation_authorized"]
        else "NO-GO"
    )

    report["physical_status"] = "NO-GO"

    output_dir = (
        ROOT / "evidencias/seguranca/v422"
    )

    output_dir.mkdir(parents=True, exist_ok=True)

    stamp = datetime.now().strftime(
        "%Y%m%d_%H%M%S_%f"
    )

    output = output_dir / f"preflight_{stamp}.json"

    with output.open("x", encoding="utf-8") as f:
        json.dump(report, f, indent=2, allow_nan=False)
        f.write("\n")

    print("\n========== FINAL DECISION ==========")
    print("SIMULATION:", report["simulation_status"])
    print("PHYSICAL NAVIGATION:", report["physical_status"])
    print("REPORT:", output)
    print("SHA256:", sha256(output))
    print("PHYSICAL COMMANDS SENT: 0")
    print("NAVIGATION AUTHORIZED: False")

    return 0 if report["simulation_authorized"] else 1


if __name__ == "__main__":
    sys.exit(main())
