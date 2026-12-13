"""Analyze monotonic movement timing records."""

import argparse
import json
from pathlib import Path


def classify(trace):
    reason = trace["cancel_reason"]

    accepted = trace["accepted_ns"]
    first = trace["pwm_first_on_ns"]
    cancelled = trace["cancel_requested_ns"]
    zero = trace["pwm_all_zero_ns"]

    nominal_deadline = accepted + trace["duration_ms"] * 1_000_000

    if first is None:
        if cancelled is not None:
            return "CANCELLED_BEFORE_PWM"

        return "NO_PWM_ACTIVATION"

    if zero is None:
        return "INCOMPLETE_STOP_EVIDENCE"

    if reason in (
        "EXPLICIT_STOP",
        "COMMUNICATION_LOST",
    ):
        if cancelled is None:
            return "INCONCLUSIVE"

        if (
            first <= cancelled <= zero
            and cancelled < nominal_deadline
            and zero < nominal_deadline
        ):
            return "EARLY_CANCELLATION_OBSERVED"

        return "INCONCLUSIVE_EARLY_CANCELLATION"

    if reason == "SUPERVISION_OR_DEADLINE":
        return "SUPERVISION_OR_DEADLINE_STOP"

    if cancelled is None:
        return "COMPLETED_WITHOUT_CANCELLATION"

    return "OTHER_CANCELLATION"


def main():
    parser = argparse.ArgumentParser()

    parser.add_argument("logfile", type=Path)

    args = parser.parse_args()

    traces = []

    for line in args.logfile.read_text(encoding="utf-8").splitlines():
        if "MOVEMENT_TRACE " not in line:
            continue

        raw = line.split("MOVEMENT_TRACE ", 1)[1]

        traces.append(json.loads(raw))

    print("=" * 60)
    print("MOVEMENT TRACE ANALYSIS")
    print("=" * 60)

    for index, trace in enumerate(traces, 1):
        print(f"\n--- Movement {index} ---")

        print(
            json.dumps(
                trace,
                indent=2,
            )
        )

        print(
            "Classification:",
            classify(trace),
        )

    print("\n" + "=" * 60)
    print(f"Movement traces found: {len(traces)}")
    print("=" * 60)

    return 0 if traces else 1


if __name__ == "__main__":
    raise SystemExit(main())
