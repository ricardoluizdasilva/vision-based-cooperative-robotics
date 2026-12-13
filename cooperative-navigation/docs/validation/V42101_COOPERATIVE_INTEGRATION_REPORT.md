# V421.0.1 — Cooperative Navigation Integration

## 1. Release information

- Date: 2026-12-09
- Experiment: EXP60C
- Platform: Raspberry Pi 5
- Previous baseline: V420.4.5c
- Mode: SIMULATION_ONLY
- Physical navigation authorized: False

## 2. Objectives

Integrate the cooperative navigation planner with the
existing execution coordinator, central safety supervisor,
simulated robot executors and real visual perception.

## 3. Implemented components

- CooperativePlanner
- CooperativeExecution
- SimulationClock
- Refactored cooperative navigation simulator
- Integrated cooperative navigation simulator
- Dedicated experimental continuous localization
- Live cooperative integration validation

## 4. Planner refactoring

Four representative scenarios were compared against the
previous dynamic cooperative navigation simulator.

All four produced identical serialized results and
identical SHA-256 digests.

- Equivalent scenarios: 4/4
- Authorized simulated actions: 325
- Confirmed simulated stops: 325
- Simulated margin violations: 0

Three stochastic scenarios retained the original navigation
failure behavior. Behavioral equivalence does not imply
successful navigation under all uncertainty conditions.

## 5. Execution contract

- Accepted simulated commands: 2
- Confirmed simulated stops: 2
- Thymio action duration: 500 ms
- Keyestudio action duration: 100 ms
- Maximum concurrent moving robots: 1
- Final supervisor state: COMPLETED
- Final executor states: DISARMED

## 6. Integrated cooperative mission

The nominal mission combined the reusable planner,
execution coordinator, central safety supervisor and
both simulated executors.

| Metric | Thymio | Keyestudio |
|---|---:|---:|
| Accepted actions | 40 | 41 |
| Replanning cycles | 41 | 42 |
| Distance travelled (cm) | 55.373 | 49.344 |
| Final position error (cm) | 1.364 | 1.130 |

- Goals reached: 2/2
- Accepted commands: 81
- Confirmed stops: 81
- Simulated margin violations: 0
- Minimum separation: 43.968937 cm
- Required separation: 27.922657 cm
- Maximum concurrent moving robots: 1
- Final supervisor state: COMPLETED

## 7. Negative integration tests

All eight injected failure conditions were rejected.

| Test | Result |
|---|---|
| Missing reference | PASS |
| Stale perception | PASS |
| Repeated frame | PASS |
| Concurrent execution request | PASS |
| Communication loss | PASS |
| Watchdog expiration | PASS |
| Excessive displacement | PASS |
| Changed perception session | PASS |

Both simulated executors stopped and remained faulted
after each injected failure.

Automatic recovery and subsequent motion requests
were blocked.

Communication loss and watchdog expiration currently
share the same coordinator-level fault reason.

## 8. Live visual perception integration

Visual session: 20261209_020138

- Real robot perception: True
- Virtual objects: True
- Required fixed references: 10, 11, 12, 13
- Accepted simulated actions: 2
- Confirmed simulated stops: 2

| Metric | Thymio | Keyestudio |
|---|---:|---:|
| Frame | 12 | 18 |
| Sensor age at dispatch (ms) | 205.850 | 210.890 |
| Action | FORWARD | FORWARD |
| Duration (ms) | 500 | 100 |

The physical robots remained stationary.

No predicted robot pose was injected into the
real localization state.

Goal completion was not claimed.

## 9. Regression validation

- Ruff: PASS
- Python compilation: PASS
- Git diff check: PASS
- Existing regression suite: 302/302
- Regression duration: 9.829 seconds
- Experimental evidence reports: 5/5

The EXP60C integration experiments were executed separately
from the existing automated regression suite.

## 10. Known limitations

- The live localization variant retains legacy experimental
  geometry and optical compensation.
- Metric position accuracy has not been validated.
- Robot orientation remains provisional.
- Elevated-plane calibration requires independent validation.
- Camera reference drift remains unresolved.
- Recovered marker size error is approximately -1.32 percent
  for Thymio and -11.58 percent for Keyestudio.
- Object positions in the live integration test are virtual.
- Distributed cooperative execution is not yet integrated.
- Simulated stop confirmation does not establish mechanical
  stop confirmation.
- The physical actuator safety boundary remains disabled.
- Existing uncertainty and motion models are experimental.
- Nominal simulated success does not establish physical safety.

## 11. Safety declaration

- Simulation only: True
- Physical commands sent: 0
- Physical motion enabled: False
- Physical navigation authorized: False
- Mechanical stop verified: False
- Physical cooperative navigation validated: False

## 12. Evidence

Directory: evidencias/seguranca/metricas

- V421_EXP60C_PLANNER_EQUIVALENCE_20261209_014934_889656.json
- V421_EXP60C_EXECUTION_CONTRACT_20261209_015339_118324.json
- V421_EXP60C_INTEGRATED_20261209_015507_803850.json
- V421_EXP60C_NEGATIVE_TESTS_20261209_015711_905517.json
- V421_EXP60C_LIVE_INTEGRATION_20261209_020137_962436.json

## 13. Next development stages

- EXP60D: Distributed cooperative integration.
- EXP60E: Operational geometric validation.
- EXP60F: Supervised individual physical navigation.
- EXP60G: Supervised cooperative physical navigation.

## 14. Conclusion

V421.0.1 establishes a reusable cooperative planner and an
integrated simulation-only execution architecture.

The nominal cooperative mission, injected failure scenarios
and live robot perception interface have been validated
within their experimental scope.

This release is not an authorization for autonomous
physical robot movement.
