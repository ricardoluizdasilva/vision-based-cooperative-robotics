"""Extended visual acquisition while robots are stopped."""

from src.navigation.physical_feedback_v421 import (
    verify_stationary,
)


def stationary_pair_extended(
    feedback,
    cutoff,
    health,
):

    health()

    first = feedback.fresh(
        cutoff,
        on_wait=health,
        timeout_s=1.2,
    )

    if (
        first["sensor_timestamp_ns"]
        <= feedback.last_sensor_timestamp
    ):
        raise RuntimeError("SENSOR_TIMESTAMP_REGRESSION")

    feedback.last_sensor_timestamp = (
        first["sensor_timestamp_ns"]
    )

    second = feedback.fresh(
        first["sensor_timestamp_ns"] + 100_000_000,
        on_wait=health,
        timeout_s=1.2,
    )

    if (
        second["sensor_timestamp_ns"]
        <= feedback.last_sensor_timestamp
    ):
        raise RuntimeError("SENSOR_TIMESTAMP_REGRESSION")

    feedback.last_sensor_timestamp = (
        second["sensor_timestamp_ns"]
    )

    verify_stationary(first, second)

    health()

    return second
