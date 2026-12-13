"""V404.11.3 - Raspberry Pi power monitoring."""

import logging
import re
import subprocess
import threading
import time

logger = logging.getLogger("PowerMonitor")


def read_power_status():
    """Read Raspberry Pi throttling flags."""

    result = subprocess.run(
        ["vcgencmd", "get_throttled"],
        capture_output=True,
        text=True,
        check=True,
        timeout=0.25,
    )

    output = result.stdout.strip()

    match = re.fullmatch(
        r"throttled=0x([0-9a-fA-F]+)",
        output,
    )

    if match is None:
        raise ValueError(f"Invalid power status: {output}")

    return int(match.group(1), 16)


class PowerMonitor:
    """Independent, latched power fault monitor."""

    def __init__(
        self,
        on_fault,
        reader=read_power_status,
        interval_s=0.1,
    ):
        if not 0 < interval_s <= 0.1:
            raise ValueError("Invalid monitoring interval")

        self._on_fault = on_fault
        self._reader = reader
        self._interval = interval_s

        self._stop_event = threading.Event()
        self._lock = threading.Lock()
        self._thread = None

        self._fault = None
        self._last_flags = None
        self._samples = 0
        self._last_sample_at = None

    def _latch_fault(self, reason):
        with self._lock:
            if self._fault is not None:
                return

            self._fault = reason

        logger.error("POWER FAULT: %s", reason)

        self._stop_event.set()

        try:
            self._on_fault(reason)

        except Exception:
            logger.exception("Power fault callback failed")
            raise

    def check_once(self):
        with self._lock:
            if self._fault is not None:
                return False

        try:
            flags = self._reader()

            if type(flags) is not int or flags < 0:
                raise ValueError("Invalid power flags")

        except Exception as exc:
            self._latch_fault(f"POWER_MONITOR_ERROR: {exc}")
            return False

        with self._lock:
            self._samples += 1
            self._last_flags = flags
            self._last_sample_at = time.monotonic()

        if flags != 0:
            self._latch_fault(f"POWER_FAULT: 0x{flags:x}")
            return False

        return True

    def _run(self):
        while not self._stop_event.is_set():
            start = time.monotonic()

            if not self.check_once():
                return

            elapsed = time.monotonic() - start

            self._stop_event.wait(max(0, self._interval - elapsed))

    def start(self):
        if self._thread is not None:
            raise RuntimeError("Power monitor already started")

        if self._stop_event.is_set():
            raise RuntimeError("Power monitor cannot restart")

        if not self.check_once():
            raise RuntimeError("Initial power validation failed")

        self._thread = threading.Thread(
            target=self._run,
            name="power-monitor",
            daemon=False,
        )

        self._thread.start()

    def stop(self, timeout=2):
        self._stop_event.set()

        if self._thread is not None:
            self._thread.join(timeout)

            if self._thread.is_alive():
                raise RuntimeError("Power monitor shutdown timeout")

    def status(self):
        with self._lock:
            return {
                "running": (self._thread is not None and self._thread.is_alive()),
                "healthy": (self._fault is None and self._last_flags == 0),
                "fault": self._fault,
                "last_flags": (
                    None if self._last_flags is None else hex(self._last_flags)
                ),
                "samples": self._samples,
                "sample_age_ms": (
                    None
                    if self._last_sample_at is None
                    else (time.monotonic() - self._last_sample_at) * 1000
                ),
                "interval_ms": (self._interval * 1000),
            }
