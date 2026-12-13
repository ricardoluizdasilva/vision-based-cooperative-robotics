"""EXP34 - Angular tolerance sensitivity analysis.

Simulation only. No physical motor access.
"""

import json
import subprocess
import sys
import statistics

from pathlib import Path
from datetime import datetime
from collections import Counter

ROOT = Path(__file__).resolve().parents[1]

source = ROOT / "scripts/simular_missao_cooperativa_v410.py"

text = source.read_text()

old = "heading_tolerance_deg=5.0,"

assert text.count(old) == 1

tolerances = (10, 12, 15, 20)

evidence = ROOT / "evidencias/seguranca/metricas"
logs = ROOT / "evidencias/seguranca/logs"

results = []

for tolerance in tolerances:

    print("\n" + "=" * 70)
    print("THYMIO ANGULAR TOLERANCE:", tolerance)

    variant = text.replace(
        old,
        (
            "heading_tolerance_deg="
            f"({tolerance}.0 if robot_id == '0' else 5.0),"
        ),
    )

    variant = variant.replace(
        "V410.2", "V410.4"
    )

    variant = variant.replace(
        "V4102", f"V4104_TOL{tolerance}"
    )

    variant = variant.replace(
        "EXP33", "EXP34"
    )

    script = (
        ROOT
        / "scripts"
        / f"simular_cooperativa_v410_tol{tolerance}.py"
    )

    script.write_text(variant)

    pattern = (
        f"V4104_TOL{tolerance}_EXP34_COOPERATIVE_*.json"
    )

    existing = set(evidence.glob(pattern))

    process = subprocess.run(
        [sys.executable, "-u", str(script)],
        cwd=ROOT,
        capture_output=True,
        text=True,
    )

    log = (
        logs
        / f"V4104_EXP34_TOL{tolerance}.log"
    )

    log.write_text(
        process.stdout + process.stderr
    )

    print(process.stdout)

    if process.stderr:
        print(process.stderr)

    generated = set(evidence.glob(pattern)) - existing

    if len(generated) != 1:

        results.append({
            "tolerance_deg": tolerance,
            "result": "FAIL",
            "reason": "MISSING_OR_AMBIGUOUS_REPORT",
            "returncode": process.returncode,
        })

        continue

    path = generated.pop()

    report = json.loads(path.read_text())

    counts = {
        "0": Counter(),
        "1": Counter(),
    }

    reversals = {
        "0": 0,
        "1": 0,
    }

    errors = []
    separations = []

    for scenario in report["results"]:

        separation = scenario.get(
            "minimum_robot_separation_cm"
        )

        if separation is not None:
            separations.append(separation)

        for mission in scenario["missions"]:

            error = mission.get("goal_error_cm")

            if error is not None:
                errors.append(error)

        for robot_id in ("0", "1"):

            actions = [
                step["action"]
                for step in scenario["history"]
                if step["robot_id"] == robot_id
            ]

            counts[robot_id].update(actions)

            reversals[robot_id] += sum(
                (a, b) in {
                    ("TURN_LEFT", "TURN_RIGHT"),
                    ("TURN_RIGHT", "TURN_LEFT"),
                }
                for a, b in zip(
                    actions,
                    actions[1:],
                )
            )

    thymio_impulses = sum(counts["0"].values())
    keyestudio_impulses = sum(counts["1"].values())

    authorized = report["authorized_impulses"]
    stopped = report["confirmed_stops"]

    passed = (
        process.returncode == 0
        and report["result"] == "PASS"
        and report["passed"] == 3
        and len(errors) == 6
        and max(errors) <= 2.0
        and len(separations) == 3
        and all(
            scenario["minimum_robot_separation_cm"]
            > scenario["required_separation_cm"]
            for scenario in report["results"]
        )
        and authorized == stopped
        and authorized == (
            thymio_impulses + keyestudio_impulses
        )
        and report["physical_commands_sent"] == 0
        and report["navigation_authorized"] is False
    )

    result = {
        "tolerance_deg": tolerance,
        "result": "PASS" if passed else "FAIL",
        "scenarios_passed": report["passed"],
        "total_impulses": (
            thymio_impulses + keyestudio_impulses
        ),
        "thymio_impulses": thymio_impulses,
        "keyestudio_impulses": keyestudio_impulses,
        "thymio_actions": dict(counts["0"]),
        "keyestudio_actions": dict(counts["1"]),
        "thymio_reversals": reversals["0"],
        "keyestudio_reversals": reversals["1"],
        "nominal_motor_time_s": (
            thymio_impulses * 0.5
            + keyestudio_impulses * 0.1
        ),
        "mean_goal_error_cm": (
            statistics.mean(errors)
            if errors else None
        ),
        "max_goal_error_cm": (
            max(errors) if errors else None
        ),
        "minimum_separation_cm": (
            min(separations)
            if separations else None
        ),
        "authorized_impulses": authorized,
        "confirmed_stops": stopped,
        "source": str(path.relative_to(ROOT)),
    }

    results.append(result)

    print("\nCONFIGURATION SUMMARY:")
    print(json.dumps(result, indent=2))


valid = [
    result for result in results
    if result["result"] == "PASS"
]

best = min(
    valid,
    key=lambda result: (
        result["nominal_motor_time_s"],
        result["thymio_reversals"],
        result["max_goal_error_cm"],
    ),
) if valid else None

print("\n" + "=" * 85)
print("EXP34 - FINAL COMPARISON")
print("=" * 85)

print(
    f"{'TOL':>5}"
    f"{'STATUS':>9}"
    f"{'TOTAL':>9}"
    f"{'THYMIO':>9}"
    f"{'KEYEST.':>9}"
    f"{'REVERSALS':>12}"
    f"{'TIME S':>10}"
    f"{'ERROR CM':>11}"
)

for result in results:

    if "total_impulses" not in result:

        print(
            result["tolerance_deg"],
            result["result"],
            result.get("reason"),
        )

        continue

    print(
        f"{result['tolerance_deg']:>5}"
        f"{result['result']:>9}"
        f"{result['total_impulses']:>9}"
        f"{result['thymio_impulses']:>9}"
        f"{result['keyestudio_impulses']:>9}"
        f"{result['thymio_reversals']:>12}"
        f"{result['nominal_motor_time_s']:>10.2f}"
        f"{str(result['max_goal_error_cm'])[:8]:>11}"
    )

summary = {
    "version": "V410.4",
    "experiment": "EXP34",
    "baseline_impulses": 793,
    "baseline_thymio_reversals": 349,
    "baseline_nominal_motor_time_s": 317.7,
    "results": results,
    "best_simulated_configuration": best,
    "navigation_authorized": False,
    "physical_commands_sent": 0,
    "result": "PASS" if best else "FAIL",
}

if best:

    print("\nBEST CONFIGURATION:")
    print(json.dumps(best, indent=2))

    reduction = 100 * (
        1 - best["total_impulses"] / 793
    )

    print("IMPULSE REDUCTION PERCENT:", reduction)

    summary["impulse_reduction_percent"] = reduction

stamp = datetime.now().strftime(
    "%Y%m%d_%H%M%S_%f"
)

output = (
    evidence
    / f"V4104_EXP34_OPTIMIZATION_{stamp}.json"
)

output.write_text(
    json.dumps(summary, indent=2, allow_nan=False)
    + "\n"
)

print("\nFINAL RESULT:", summary["result"])
print("PHYSICAL COMMANDS SENT: 0")
print("REPORT:", output)

raise SystemExit(0 if best else 1)
