"""Sensor acquisition freshness validation."""

import time


def boottime_ns():

    return time.clock_gettime_ns(
        time.CLOCK_BOOTTIME
    )


def validate_sensor_freshness(
    perception,
    max_age_ms=500,
    after_stop_ns=None,
    now_ns=None,
):

    if not isinstance(perception, dict):
        return False, "INVALID_PERCEPTION_SCHEMA"

    if perception.get("localization_valid") is not True:
        return False, "LOCALIZATION_INVALID"

    timestamp = perception.get(
        "sensor_timestamp_ns"
    )

    if type(timestamp) is not int or timestamp <= 0:
        return False, "INVALID_SENSOR_TIMESTAMP"

    now_ns = (
        boottime_ns()
        if now_ns is None
        else now_ns
    )

    age_ms = (
        now_ns - timestamp
    ) / 1e6

    if age_ms < 0:
        return False, "FUTURE_SENSOR_TIMESTAMP"

    if age_ms > max_age_ms:
        return False, "STALE_SENSOR_FRAME"

    if after_stop_ns is not None:

        if timestamp <= after_stop_ns:

            return False, "FRAME_ACQUIRED_BEFORE_STOP"

    return True, "SENSOR_FRAME_VALID"
