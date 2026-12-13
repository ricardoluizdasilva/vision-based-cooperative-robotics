# V420.4.4.7b.3 - Concurrent and Terminal State Safety

Date: 2026-12-08

## Reference release

- Version: V420.4.4.7b.1
- Commit: e326a64

## Concurrency corrections

- Shared authorization and supervisor lock.
- Final communication validation before logical transitions.
- Canonical first-fault propagation.
- Revocation propagation outside the logical decision lock.

## Concurrency validation

- Initial diagnostic: 3 failed.
- Corrected diagnostic: 3 passed.
- Repeated executions: 30 passed.
- Selected regression: 136 passed.
- Intermediate full regression: 569 passed.

## Terminal state corrections

- Canonical active action state.
- Revoked command identifier preservation.
- Removal of duplicated coordinator action state.
- Immutable completed mission history.
- Separate post-completion fault recording.
- Rejection of heartbeat after completion.

## Implementation recovery

An initial patch failed before updating the authorization
model while dependent components were updated.

This produced 17 regression failures.

The authorization model was subsequently recovered
using an unambiguous constructor anchor and AST validation.

Component compatibility: PASS.

## Final regression

- Terminal state tests: 9 passed.
- Selected regression: 145 passed.
- Full regression: 578 passed.
- Subtests: 59 passed.
- Failed tests: 0.
- Full regression duration: 24.49 seconds.
- Scoped static analysis: PASS.
- Git diff check: PASS.

## Logical revocation measurements

Three measurement series, each with ten trials:

- V420.4.4.7a maximum upper bound: 513.799 ms.
- V420.4.4.7b.1 maximum upper bound: 516.977 ms.
- V420.4.4.7b.2 maximum upper bound: 515.946 ms.

Heartbeat timeout: 500 ms.
Nominal supervision interval: 20 ms.

All measurements used simulated hardware.

These results do not establish hard real-time guarantees,
mechanical stopping latency, or absence of all races.

## Outstanding requirements

- Local authorization expiration.
- Active action verification deadline.
- Additional protocol-level terminal state validation.
- Distributed regression.
- Independent mechanical stop verification.

## Conclusion

Concurrent transition validation: PASS for tested cases.
Terminal state validation: PASS for tested cases.
Full regression: PASS.

Physical autonomous execution: NOT AUTHORIZED.
