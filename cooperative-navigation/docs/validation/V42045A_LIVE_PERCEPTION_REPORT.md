# V420.4.5a - Live Perception and Distributed Simulation

## 1. Identification

- Date: 2026-12-08
- Platform: Raspberry Pi 5
- Previous baseline: V420.4.4.7c
- Previous commit: 426b8b7
- Branch: feature/v420-autonomous-navigation
- Execution mode: Simulation only
- Physical navigation authorized: False

## 2. Objectives

- Integrate current visual perception with autonomous planning.
- Support multiple characterized objects in the arena.
- Validate sensor freshness throughout decision generation.
- Integrate live decisions with distributed KRCP authorization.
- Reject unavailable or expired visual observations.

## 3. Architecture

The Raspberry Pi 5 provides centralized visual perception,
metric localization, object detection, occupancy modelling,
path planning and autonomous decision generation.

The Raspberry Pi 4 provides supervised distributed mission
authorization using a simulated motor interface.

No physical actuation was authorized in this version.

## 4. Multi-object scene

Supported experimental object classes:

| Object | Physical radius cm | Margin cm | Occupancy radius cm |
|---|---:|---:|---:|
| Cup | 5.75 | 3.00 | 8.75 |
| Bottle | 2.50 | 3.00 | 5.50 |

Bottle height: 14.2 cm.

The object catalogue externalizes physical dimensions,
experimental margins and duplicate-resolution rules.

The cup/bowl ambiguity was confirmed by the operator.

Observed duplicate characteristics:

- Bounding-box IoU: 0.9863438269
- Estimated position difference: 0.0578551628 cm
- Relative confidence: 0.5288907189
- Resolution rule: high_overlap

Original detections are preserved for auditing.

Unknown objects and ambiguous target selections are rejected.

## 5. EXP57A - Synchronized perception

Result: PASS

- Valid observations: 10
- Distinct consecutive frames: 10
- Mean sensor age: 321.604 ms
- Maximum sensor age: 340.718 ms
- Minimum remaining freshness: 159.282 ms
- Acquisition duration: 2.579 s
- Stale read rejections: 44
- Repeated frame rejections: 82
- Physical commands: 0

Repeated read rejections are not distinct camera frames.

The synchronized consumer improved frame selection without
changing camera resolution or the 500 ms freshness limit.

## 6. EXP57B - Live autonomous decisions

Result: PASS

Reference mission:

V420_MISSION_20261208_040932_811244.json

- Target: cup
- Retained objects: 2
- Obstacles: Thymio, bottle and cup
- Initial path length: 43.812165 cm
- Independent live decisions: 10
- Distinct consecutive frames: 10
- Selected action: TURN_RIGHT in all trials
- Mean planning duration: 47.545 ms
- Maximum planning duration: 51.951 ms
- Mean sensor age after decision: 396.505 ms
- Maximum sensor age after decision: 443.312 ms
- Minimum remaining freshness: 56.688 ms
- Physical commands: 0

The ten trials used independent mission managers and a
stationary physical robot.

These trials do not represent physical closed-loop navigation.

## 7. EXP57C - Distributed live integration

Result: PASS

Mission ID: exp57c-live-perception

- Live localization frame: 259
- Selected action: TURN_RIGHT
- Sensor age before dispatch: 380.450 ms
- Dispatch duration: 10.583 ms
- KRCP action RTT: 10.477 ms
- Sensor age after ACK: 391.059 ms
- Remaining freshness after ACK: 108.941 ms
- Verified simulated actions: 1
- Physical commands: 0
- Mechanical stop verified: False
- Goal completion claimed: False
- Server terminal reason: REMOTE_STOP
- Client terminal reason: MISSION_ABORTED

The mission was deliberately terminated without claiming
that the physical target had been reached.

## 8. EXP57D - Invalid perception

Result: PASS

Mission ID: exp57d-invalid-perception

The localization process was intentionally stopped.

- Mission initialization: successful
- Client rejection: FRESH_OBSERVATION_TIMEOUT
- Acquisition timeout: 5 seconds
- Server supervisor cycles: 246
- Verified simulated actions: 0
- Active command after termination: null
- Pending authorization: False
- Server terminal reason: REMOTE_STOP
- Physical commands: 0

A previous attempt failed during the initial KRCP PING.
The subsequent attempt passed without changing timeouts.

The underlying cause of the earlier communication delay
was not established.

## 9. Regression validation

Raspberry Pi 5:

- Python system environment: 3.13.5
- Full regression environment: Conda thymio, Python 3.10.22
- Full regression: 273 tests passed
- Final regression duration: 9.745 seconds
- Object scene tests: 12 passed
- Live runner tests: 10 passed
- Scoped Ruff checks: PASS
- Git diff check: PASS

The initial system-Python regression could not import two
Thymio test modules because thymiodirect was unavailable.

The dependency was already installed in the thymio
environment. No package installation was required.

Ruff SIM117 was corrected in the test module.

## 10. Raspberry Pi 4 recovery

After an unexpected power interruption:

- Raspberry Pi 4 booted successfully.
- Root filesystem mounted read/write.
- No storage corruption indicators were observed.
- Git integrity check completed successfully.
- Baseline commit and version were preserved.
- Regression: 585 tests and 59 subtests passed.

These checks do not constitute an offline full-media
integrity certification of the microSD.

## 11. Limitations

- Physical motion remains unauthorized.
- Absolute robot orientation remains provisional.
- Robot marker geometry requires physical validation.
- Object positions are experimental estimates.
- Duplicate-resolution thresholds are experimental.
- Objects are localized during mission initialization;
  continuous object tracking is not implemented.
- Sensor freshness is checked by the client before dispatch
  and after acknowledgement.
- End-to-end executor-side freshness enforcement remains
  to be implemented and validated before physical operation.
- Simulated verification is not mechanical stop verification.
- Timing measurements are experimental, not hard real-time
  guarantees.
- Physical closed-loop cooperative navigation remains pending.

## 12. Conclusion

V420.4.5a experimental validation: PASS.

All four planned experiments were completed successfully.

This version establishes a simulation-only integration
baseline for subsequent incremental physical validation.

The next development phase is V420.4.5b.
