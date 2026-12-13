"""
V402 - Keyestudio KS0223
Python Environment Validation
"""

import importlib
import platform
import sys
import time

MODULES = [
    "socket",
    "json",
    "time",
    "threading",
    "asyncio",
    "logging",
    "queue",
    "signal",
    "dataclasses",
    "unittest",
    "platform",
    "pathlib",
]


def main():
    print("=" * 50)
    print("V402 - PYTHON ENVIRONMENT CHECK")
    print("=" * 50)

    print(f"\nPython: {platform.python_version()}")
    print(f"Architecture: {platform.machine()}")
    print(f"Hostname: {platform.node()}")
    print(f"Interpreter: {sys.executable}")
    print(f"Environment: {sys.prefix}")
    print(f"Base environment: {sys.base_prefix}")

    virtual_env = sys.prefix != sys.base_prefix

    print(f"Virtual environment active: {virtual_env}")

    print("\n--- STANDARD LIBRARY CHECK ---")

    failures = 0

    for module_name in MODULES:
        try:
            importlib.import_module(module_name)
            print(f"[OK] {module_name}")
        except ImportError as exc:
            print(f"[ERROR] {module_name}: {exc}")
            failures += 1

    print("\n--- MONOTONIC CLOCK CHECK ---")

    start = time.monotonic()
    time.sleep(0.5)
    elapsed = time.monotonic() - start

    print("Expected duration: 0.500 seconds")
    print(f"Measured duration: {elapsed:.3f} seconds")

    clock_ok = elapsed >= 0.5

    print(f"Clock check: {'PASS' if clock_ok else 'FAIL'}")

    success = virtual_env and failures == 0 and clock_ok

    print("\n" + "=" * 50)
    print(f"RESULT: {'PASS' if success else 'FAIL'}")
    print("=" * 50)

    return 0 if success else 1


if __name__ == "__main__":
    sys.exit(main())
