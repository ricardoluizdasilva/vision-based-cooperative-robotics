"""V412.3 - EXP40A live perception validation.

Read-only experiment.
No physical motor access.
"""

import json
import time
import statistics

from pathlib import Path
from collections import Counter
from datetime import datetime

from src.safety.sensor_freshness import (
    validate_sensor_freshness,
    boottime_ns,
)


ROOT = Path(__file__).resolve().parents[1]
STATE_PATH = ROOT / "runtime/robot_poses.json"

TARGET = 100
MAX_SENSOR_AGE_MS = 500
MIN_USABLE_PERCENTAGE = 95


def main():

    samples = []
    reasons = Counter()
    seen = set()

    session = None

    started = time.monotonic()
    deadline = started + 120

    print("EXP40A - LIVE PERCEPTION VALIDATION")
    print("TARGET:", TARGET)
    print("PHYSICAL MOTION: DISABLED")

    while len(samples) < TARGET:

        if time.monotonic() > deadline:
            print("COLLECTION TIMEOUT")
            break

        try:
            state = json.loads(
                STATE_PATH.read_text()
            )
        except (OSError, ValueError):
            time.sleep(0.02)
            continue

        current_session = state.get("session")

        if state.get("reason") == "LOCALIZATION_STOPPED":
            print("LOCALIZATION STOPPED")
            break

        if session is None:
            session = current_session

        if current_session != session:
            raise RuntimeError(
                "LOCALIZATION_SESSION_CHANGED"
            )

        frame_id = state.get("frame_id")

        key = (session, frame_id)

        if key in seen:
            time.sleep(0.02)
            continue

        seen.add(key)

        now = boottime_ns()

        valid, reason = validate_sensor_freshness(
            state,
            max_age_ms=MAX_SENSOR_AGE_MS,
            now_ns=now,
        )

        sensor_ns = state.get(
            "sensor_timestamp_ns"
        )

        age_ms = (
            (now - sensor_ns) / 1e6
            if type(sensor_ns) is int
            else None
        )

        robots = state.get("robots", {})
        references = state.get(
            "fixed_references", []
        )

        both_robots = (
            {"0", "1"}.issubset(robots)
        )

        references_ok = (
            isinstance(references, list)
            and {10, 11, 13}.issubset(
                set(references)
            )
        )

        usable = (
            state.get("localization_valid") is True
            and valid
            and both_robots
            and references_ok
            and state.get(
                "navigation_authorized"
            ) is False
        )

        samples.append({
            "frame_id": frame_id,
            "session": session,
            "sensor_timestamp_ns": sensor_ns,
            "sensor_age_ms": age_ms,
            "localization_valid": (
                state.get("localization_valid")
                is True
            ),
            "sensor_fresh": valid,
            "freshness_reason": reason,
            "both_robots_detected": both_robots,
            "fixed_references": references,
            "references_ok": references_ok,
            "usable": usable,
            "navigation_authorized": (
                state.get("navigation_authorized")
            ),
            "robots": robots,
        })

        if not usable:

            if not valid:
                reasons[str(reason)] += 1
            elif not both_robots:
                reasons["MISSING_ROBOT"] += 1
            elif not references_ok:
                reasons["MISSING_REFERENCE"] += 1
            else:
                reasons["INVALID_STATE"] += 1

        if len(samples) % 10 == 0:

            count = sum(
                s["usable"] for s in samples
            )

            print(
                f"FRAMES: {len(samples)}/{TARGET}"
                f" | USABLE: {count}",
                flush=True,
            )

        time.sleep(0.01)

    elapsed = time.monotonic() - started

    usable = [
        s for s in samples if s["usable"]
    ]

    ages = [
        s["sensor_age_ms"] for s in usable
        if s["sensor_age_ms"] is not None
    ]

    percentage = (
        100 * len(usable) / len(samples)
        if samples else 0
    )

    report = {
        "version": "V412.3",
        "experiment": "EXP40A",
        "session": session,
        "frames_collected": len(samples),
        "valid_frames": sum(
            s["localization_valid"]
            for s in samples
        ),
        "fresh_frames": sum(
            s["sensor_fresh"]
            for s in samples
        ),
        "usable_frames": len(usable),
        "usable_percentage": percentage,
        "elapsed_seconds": elapsed,
        "observed_fps": (
            len(samples) / elapsed
        ),
        "mean_sensor_age_ms": (
            statistics.mean(ages)
            if ages else None
        ),
        "median_sensor_age_ms": (
            statistics.median(ages)
            if ages else None
        ),
        "max_sensor_age_ms": (
            max(ages) if ages else None
        ),
        "rejection_reasons": dict(reasons),
        "navigation_authorized": False,
        "physical_commands_sent": 0,
        "samples": samples,
    }

    report["result"] = (
        "PASS"
        if (
            len(samples) == TARGET
            and percentage >= MIN_USABLE_PERCENTAGE
            and all(
                s["navigation_authorized"] is False
                for s in samples
            )
        )
        else "FAIL"
    )

    output = (
        ROOT / "evidencias/seguranca/metricas"
        / (
            "V4123_EXP40A_LIVE_PERCEPTION_"
            + datetime.now().strftime(
                "%Y%m%d_%H%M%S_%f"
            )
            + ".json"
        )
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

    for key, value in report.items():

        if key != "samples":
            print(f"{key.upper()}: {value}")

    print("REPORT:", output)

    return 0 if report["result"] == "PASS" else 1


if __name__ == "__main__":
    raise SystemExit(main())
