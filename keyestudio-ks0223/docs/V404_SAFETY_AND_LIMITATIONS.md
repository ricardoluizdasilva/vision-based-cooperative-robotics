# V404 - Safety and Known Limitations

## Validated Functions

- Timed motor command execution.
- Fundamental physical movements.
- STOP cancellation.
- Disconnection cancellation.
- Heartbeat timeout detection.
- Motion rejection after watchdog timeout.
- Prevention of automatic rearming.
- Independent power monitoring.
- Controlled server shutdown.

## Experimental Limitations

- Software timing does not establish independent
  electrical or mechanical stopping latency.
- Linux and Python do not provide certified
  hard real-time guarantees.
- The software watchdog is not equivalent to
  an independent hardware emergency-stop circuit.
- Successful experiments do not establish the
  absence of all possible failure conditions.
- Ultrasonic sensor integration was deferred.

## Known Incident

The initial heartbeat timeout experiment was
interrupted during preparation.

A subsequent attempt using a fresh server
instance completed 30/30 checks successfully.

The root cause of the initial failure remains
undetermined.

See V404_INCIDENT_REGISTER.md.

## Cooperative Navigation Requirements

Before autonomous cooperative motion:

1. Validate localisation freshness.
2. Validate robot heading and kinematic centre.
3. Validate obstacle positions and safety margins.
4. Confirm communication with both robots.
5. Provide bounded movement commands.
6. Stop upon invalid or stale perception.
7. Prevent simultaneous conflicting movement.
8. Verify actual motion and stopping behaviour.

## Conclusion

V404 is a bench-validated experimental local executor.

It must not be interpreted as certification of
the complete cooperative navigation system.
