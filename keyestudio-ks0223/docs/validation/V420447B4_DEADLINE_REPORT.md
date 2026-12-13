# V420.4.4.7b.4 - Mission Deadline Validation

Date: 2026-12-08

## Reference release

- Version: V420.4.4.7b.1
- Commit: e326a64

## Release consolidation

This release consolidates the changes developed
and validated during V420.4.4.7b.2, b.3 and b.4.

The intermediate versions b.2 and b.3 were not
published as independent Git releases.

## Deadline configuration

Simulation-only parameters:

- Local authorization timeout: 30 seconds.
- Mission timeout: 60 seconds.
- Heartbeat timeout: 500 milliseconds.
- Action authorization TTL: up to 500 milliseconds.
- Active action verification timeout: 2 seconds.
- Nominal supervision interval: 20 milliseconds.

## Implementation

- Centralized local authorization deadline.
- Independent local authorization expiration.
- Active action verification deadline.
- Deadline validation before stop confirmation.
- Deadline cleanup following verification or revocation.
- Preservation of revoked command traceability.

## Experimental validation

Initial deadline diagnostic:

- Passed: 1.
- Failed: 4.

Corrected deterministic tests:

- Passed: 5.
- Failed: 0.

Independent supervision tests:

- Passed: 2.
- Failed: 0.

Independent supervision tests used shortened
100 millisecond deadlines.

## Regression evolution

- V420.4.4.6b: 539 passed.
- V420.4.4.7b.1: 566 passed.
- V420.4.4.7b.2: 569 passed.
- V420.4.4.7b.3: 578 passed.
- V420.4.4.7b.4: 585 passed.

## Final regression

- Passed tests: 585.
- Failed tests: 0.
- Passed subtests: 59.
- Duration: 25.03 seconds.

## Limitations

The implemented deadlines apply to the simulation model.

The tests do not establish hard real-time guarantees,
mechanical stopping latency, or safety certification.

Distributed regression and additional protocol-level
validation remain outstanding.

## Conclusion

Deadline validation: PASS.
Independent deadline supervision: PASS.
Full functional regression: PASS.

Physical autonomous execution: NOT AUTHORIZED.
