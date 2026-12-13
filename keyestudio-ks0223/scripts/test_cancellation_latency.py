"""V404 - Motor cancellation latency experiment.

Real threads and real cancellation events.
Simulated GPIO and PWM only.
No physical motor operations.
"""

import math
import statistics
import threading
import time
from unittest.mock import MagicMock

from src.hardware.motors import MotorController

EXPERIMENTS = 100
CANCEL_DELAY_S = 0.05

TARGET_P95_MS = 10
TARGET_MAX_MS = 20


def percentile(values, probability):
    """Calculate percentile using nearest-rank method."""

    ordered = sorted(values)

    index = max(
        0,
        math.ceil(probability * len(ordered)) - 1,
    )

    return ordered[index]


def run_experiment():
    """Execute one cancellation experiment."""

    gpio = MagicMock()

    gpio.LOW = 0
    gpio.HIGH = 1

    gpio.input.return_value = 0
    gpio.PWM.side_effect = lambda *args: MagicMock()

    cancel_event = threading.Event()
    movement_started = threading.Event()
    terminate_worker = threading.Event()

    timestamps = {}
    worker_errors = []
    active_channels = set()

    with MotorController(gpio=gpio) as controller:

        def record_pwm(name, duty):
            if duty > 0:
                active_channels.add(name)

                if len(active_channels) == 4:
                    movement_started.set()

            else:
                active_channels.discard(name)

                if (
                    not active_channels
                    and "cancel_requested" in timestamps
                    and "stopped" not in timestamps
                ):
                    timestamps["stopped"] = time.monotonic_ns()

        for name, pwm in controller.pwm_channels.items():

            def make_callback(motor_name):
                return lambda duty: record_pwm(
                    motor_name,
                    duty,
                )

            pwm.ChangeDutyCycle.side_effect = make_callback(name)

        def cancel_worker():
            try:
                if not movement_started.wait(timeout=1):
                    raise RuntimeError("Movement was not activated")

                if terminate_worker.wait(CANCEL_DELAY_S):
                    return

                timestamps["cancel_requested"] = time.monotonic_ns()

                cancel_event.set()

            except Exception as exc:
                worker_errors.append(str(exc))
                cancel_event.set()

        worker = threading.Thread(
            target=cancel_worker,
            name="simulated-watchdog",
        )

        worker.start()

        try:
            completed = controller.forward(
                speed=30,
                duration_ms=200,
                cancel_event=cancel_event,
            )

        finally:
            terminate_worker.set()
            worker.join(timeout=2)

        if worker.is_alive():
            raise RuntimeError("Cancellation worker did not terminate")

        if worker_errors:
            raise RuntimeError("; ".join(worker_errors))

        if completed:
            raise RuntimeError("Movement completed instead of cancelling")

        if active_channels:
            raise RuntimeError("PWM channels still active")

        if not cancel_event.is_set():
            raise RuntimeError("Cancellation event was not signalled")

        if "cancel_requested" not in timestamps:
            raise RuntimeError("Missing cancellation timestamp")

        if "stopped" not in timestamps:
            raise RuntimeError("Missing stop timestamp")

        latency_ns = timestamps["stopped"] - timestamps["cancel_requested"]

        return latency_ns / 1_000_000


def main():
    latencies = []
    failures = 0

    print("=" * 60)
    print("V404 - MOTOR CANCELLATION LATENCY")
    print("=" * 60)

    print(f"Experiments: {EXPERIMENTS}")
    print("GPIO: SIMULATED")
    print("Threads: REAL")
    print("Movement duration: 200 ms")
    print("Cancellation delay: 50 ms")
    print("Duty cycle: 30%")
    print()

    start = time.monotonic()

    for index in range(1, EXPERIMENTS + 1):
        try:
            latency = run_experiment()
            latencies.append(latency)

            print(
                f"EXP-{index:03d} | PASS | Latency: {latency:.6f} ms",
                flush=True,
            )

        except Exception as exc:
            failures += 1

            print(
                f"EXP-{index:03d} | FAIL | {exc}",
                flush=True,
            )

    elapsed = time.monotonic() - start

    print("\n" + "=" * 60)
    print("EXPERIMENTAL RESULTS")
    print("=" * 60)

    print(f"Successful: {len(latencies)}")
    print(f"Failures: {failures}")
    print(f"Total time: {elapsed:.3f} s")

    if not latencies:
        print("RESULT: FAIL")
        return 1

    p95 = percentile(latencies, 0.95)
    p99 = percentile(latencies, 0.99)
    maximum = max(latencies)

    print(f"Minimum: {min(latencies):.6f} ms")
    print(f"Maximum: {maximum:.6f} ms")
    print(f"Mean: {statistics.mean(latencies):.6f} ms")
    print(f"Median: {statistics.median(latencies):.6f} ms")
    print(f"P95: {p95:.6f} ms")
    print(f"P99: {p99:.6f} ms")

    if len(latencies) > 1:
        print(f"Standard deviation: {statistics.stdev(latencies):.6f} ms")

    p95_pass = p95 <= TARGET_P95_MS
    max_pass = maximum <= TARGET_MAX_MS

    print(f"P95 target <= {TARGET_P95_MS} ms: {'PASS' if p95_pass else 'FAIL'}")

    print(f"Maximum target <= {TARGET_MAX_MS} ms: {'PASS' if max_pass else 'FAIL'}")

    passed = failures == 0 and len(latencies) == EXPERIMENTS and p95_pass and max_pass

    print("\nRESULT:", "PASS" if passed else "FAIL")
    print("=" * 60)

    return 0 if passed else 1


if __name__ == "__main__":
    raise SystemExit(main())
