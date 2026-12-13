# V420.4.5b - Optimized Perception and Distributed Temporal Simulation

## 1. Scope

Optimization of continuous ArUco localization and integration
of live autonomous decisions with distributed temporal
authorization.

Physical navigation remains disabled.

## 2. Baseline

- Previous version: V420.4.5a
- Previous commit: b6575be
- Branch: feature/v420-autonomous-navigation
- Regression Python: 3.10.22
- Regression environment: Conda thymio

## 3. Geometry audit

Previously acquired physical measurements and calibration
evidence were recovered.

EXP14 and EXP15 demonstrated sub-centimetre position
errors in two historical static configurations.

EXP43A demonstrated substantially larger spatial errors
after camera realignment, reaching approximately 17.56 cm.

The original independent angular validation passed for
Keyestudio but failed for Thymio.

Consequently, absolute workspace accuracy remains
unvalidated.

## 4. Initial challenge timing

30 local challenge timing trials were performed using the
original full-resolution localization pipeline.

- Observations available: 30/30
- Within estimated budget: 1/30
- Estimated success rate: 3.33%
- Mean capture wait: 196.615243 ms
- Mean sensor age: 323.790236 ms
- Mean estimated total: 597.356215 ms
- Maximum estimated total: 660.084791 ms
- Authorization budget: 500 ms

Planning and communication were estimated in this test.

## 5. ArUco multiresolution benchmark

Resolution of original image: 4056 x 3040 pixels.

Three detection strategies were compared using the same
historical image.

30 trials per strategy.

All six expected markers were detected in every trial.

| Strategy | Mean ms | Mean corner difference px | Maximum difference px |
|---|---:|---:|---:|
| FULL | 226.464062 | 0.000000 | 0.000000 |
| HALF | 84.830674 | 0.308101 | 0.677683 |
| HALF_REFINED | 84.527717 | 0.008564 | 0.039537 |

HALF_REFINED was selected.

- Speedup: 2.679x
- Detection latency reduction: 62.67%

The benchmark compares image-space corner estimates,
not independently measured physical positions.

## 6. Optimized continuous localization

The original camera acquisition resolution and geometric
pipeline were preserved.

An experimental localization script was introduced:

scripts/localizacao_cinematica_v42045b.py

Detection is performed at half resolution, followed by
corner restoration and subpixel refinement at full resolution.

Results:

- Observations collected: 100
- Rejected reads: 0
- Skipped published frame IDs: 0
- Mean sensor age: 199.958484 ms
- Maximum sensor age: 214.200416 ms
- Effective observed frequency: 9.081257 Hz
- Mean reference RMS: 0.921709 cm

Marker-size reconstruction discrepancies remain.

## 7. Optimized challenge timing

30 additional challenge trials were performed.

- Observations available: 30/30
- Within estimated budget: 30/30
- Estimated success rate: 100%
- Mean capture wait: 60.437143 ms
- Mean sensor age: 187.694020 ms
- Mean estimated total: 325.081899 ms
- Maximum estimated total: 365.255433 ms
- Minimum estimated remaining budget: 134.744567 ms

The mean estimated total decreased by approximately 45.58%.

Planning and communication remain estimates in this test.

## 8. Temporal integration components

- LiveTemporalCodec
- LiveTemporalSession
- LiveTemporalRunner
- Distributed live temporal validation entry point
- Distributed expiration validation entry point

The original autonomous mission components were preserved.

## 9. Positive distributed experiment

Mission: exp58c-live-temporal

Source mission:

evidencias/missoes/V420_MISSION_20261208_210450_514926.json

Target: cup

Additional object: bottle

- Visual session: 20261208_211421
- Frame: 1331
- Selected action: TURN_RIGHT
- Command ID: c3a539dfe65d4c529190a09efd4ef6c1

Measured timing:

| Metric | Milliseconds |
|---|---:|
| Challenge roundtrip | 8.166586 |
| Post-challenge capture wait | 98.724805 |
| Observation and planning | 329.736329 |
| Sensor age at decision | 231.035246 |
| Action roundtrip | 12.645416 |
| Challenge to action ACK | 350.575108 |
| Remaining client budget | 149.424892 |
| Server authorization consumption | 343.214889 |

The observation timestamp was later than the locally
recorded challenge reception timestamp.

One simulated action was verified.

Physical commands sent: 0.

Mechanical stop verified: false.

Goal completion claimed: false.

Result: PASS.

## 10. Negative distributed experiment

Mission: exp58c-temporal-expiration

- Challenge TTL: 500 ms
- Programmed wait: 650 ms
- Client rejection: FAULT_LATCHED
- Server rejection: AUTHORIZATION_EXPIRED
- Consumed authorizations: 0
- Completed simulated actions: 0
- Physical commands: 0

Result: PASS.

The exact revocation instant was not measured.

## 11. Integration difficulties

External YOLO detections prevented mission initialization
during some attempts.

A PlayStation controller outside the arena was identified
by the operator after an incorrect mouse classification.

A later capture succeeded with the two relevant objects.

No object-validation rule was disabled.

The temporal server initially encountered an exact-type
compatibility issue, resolved by a dedicated server class.

An SSH connection attempt occurred before the local
forwarding listener became available.

Successful communication was subsequently established.

## 12. Regression

New tests:

- Temporal codec and session: 19
- Temporal runner: 10

Previous baseline: 273 tests.

Final result:

- 302 tests passed
- Duration: 9.814 seconds
- Ruff: PASS
- Git integrity: PASS

The reference simulated mission retained the same
59-action sequence and final pose.

## 13. Limitations and future work

- Physical navigation remains unauthorized.
- Absolute geometric accuracy remains unvalidated.
- Multi-object obstacle retention throughout autonomous
  replanning requires additional verification.
- Object positions are initialized from a static scene.
- Only one successful distributed live temporal
  transaction was measured.
- Temporal validity through actual motor activation
  remains unvalidated.
- Independent mechanical stopping remains unvalidated.
- No complete physical autonomous mission was demonstrated.

## 14. Conclusion

V420.4.5b demonstrates improved visual processing
performance and the feasibility of a distributed temporal
authorization transaction within a 500 ms budget.

This is a simulation baseline, not a physical navigation
safety certification.
