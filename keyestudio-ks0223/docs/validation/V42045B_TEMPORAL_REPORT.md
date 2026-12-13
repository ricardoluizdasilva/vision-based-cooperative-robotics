# V420.4.5b - Distributed Temporal Authorization

## 1. Scope

Experimental distributed temporal authorization for the
Keyestudio KS0223 autonomous navigation system.

This version is strictly simulation-only.

Physical motor execution and autonomous physical navigation
remain disabled.

## 2. Baseline

- Previous version: V420.4.5a
- Previous commit: ce2c894
- Branch: feature/v420-autonomous-navigation
- Python: 3.13.5
- Ruff: 0.17.6

## 3. Implemented components

- LiveTemporalAuthorization
- LiveTemporalProtocol
- LiveTemporalServer
- Temporal simulation server entry point

The existing physical executor, watchdogs, safety components
and original autonomous mission protocol were preserved.

## 4. Temporal authorization contract

- Executor-local monotonic clock.
- Maximum challenge lifetime: 500 ms.
- Single-use challenge nonce.
- Mission identity binding.
- Authorized action scope.
- Visual session and frame identification.
- Explicit local experimental authorization.
- Rejection of expired and reused challenges.
- Legacy action bypass blocked.
- Physical actuator commands prohibited.

The model does not compare absolute monotonic timestamps
from different Raspberry Pi devices.

## 5. Deterministic validation

### EXP58C.1 - Temporal authorization

22 tests passed.

### EXP58C.3a - Autonomous action scope

20 additional tests passed.

### EXP58C.3c - KRCP protocol integration

23 additional tests passed.

Total new tests: 65.

Protocol integration tests use mocked mission operations.

## 6. Positive distributed experiment

Mission: exp58c-live-temporal

- Challenge TTL: 500 ms
- Visual session: 20261208_211421
- Frame: 1331
- Action: TURN_RIGHT
- Command ID: c3a539dfe65d4c529190a09efd4ef6c1
- Challenge issued: 6019576690217 ns
- Challenge consumed: 6019919905106 ns
- Elapsed time: 343.214889 ms
- Remaining budget: 156.785111 ms
- Completed simulated pulses: 1
- Pending authorization: false
- Active command: null
- Mock motor move calls: 0
- Physical commands sent: 0

Result: PASS for the experimental temporal transaction.

The final REMOTE_STOP and INCOMPLETE_OR_REVOKED states
are consistent with deliberate termination after one action.

No destination completion was claimed.

## 7. Negative distributed experiment

Mission: exp58c-temporal-expiration

- Challenge TTL: 500 ms
- Programmed client wait: 650 ms
- Client rejection: FAULT_LATCHED
- Server fault: AUTHORIZATION_EXPIRED
- Temporal authorization consumed: false
- Pending authorization: false
- Completed simulated pulses: 0
- Active command: null
- Mock motor move calls: 0
- Physical commands sent: 0

Result: PASS.

The evidence confirms rejection following expiration.

The exact revocation time was not measured.
Independent expiration without incoming messages
was not established by this experiment.

## 8. Integration difficulties

The original autonomous TCP server required an exact
protocol type and rejected the temporal protocol subclass.

A dedicated LiveTemporalServer was introduced, preserving
the original server and its loopback restrictions.

Initial connection failures were also observed while the
SSH forwarding listener was unavailable.

The successful experiment used an authenticated SSH tunnel.

## 9. Full regression

Previous baseline:

- 585 tests
- 59 subtests

New temporal tests:

- 65 tests

Final result:

- 650 tests passed
- 59 subtests passed
- Duration: 25.35 seconds
- Ruff: PASS
- Git integrity: PASS

Regression evidence:

evidencias/logs/V42045B_FULL_REGRESSION_20261208_212329.log

## 10. Limitations

- No physical motor execution was performed.
- The server trusts the client's perception-valid declaration.
- Challenge consumption and logical action acceptance
  are separate operations.
- Independent challenge expiration without incoming
  messages remains unvalidated.
- Temporal validity at actual PWM activation is unvalidated.
- Mechanical stopping was not independently certified.
- Physical navigation authorization remains false.

## 11. Conclusion

V420.4.5b establishes a validated experimental baseline
for distributed temporal authorization in simulation.

It does not authorize physical autonomous navigation.
