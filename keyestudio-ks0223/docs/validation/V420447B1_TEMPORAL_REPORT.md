# V420.4.4.7b.1 - Temporal Safety Validation

Date: 2026-12-08

## Reference release

- Version: V420.4.4.6b
- Commit: 44e68b4

## Confirmed defects

- NaN clock accepted during authorization.
- Negative infinity accepted during authorization.
- Regressive clock accepted during authorization.
- Inconsistent first-fault return value.

## Corrections

- Centralized clock validation.
- Rejection of non-finite clock values.
- Rejection of clock regression.
- Fail-closed handling of clock exceptions.
- Preservation of the first recorded fault reason.

## Deterministic validation

- Initial diagnostic: 4 passed, 4 failed.
- Corrected diagnostic: 8 passed.
- Extended boundary suite: 17 passed.
- Selected regression: 133 passed.
- Full regression: 566 passed.
- Subtests: 59 passed.

## EXP55A - Logical revocation latency

Configuration:

- Heartbeat timeout: 500 ms.
- Nominal supervision interval: 20 ms.
- Trials per measurement series: 10.
- Clock: local time.monotonic.
- Hardware backend: simulated.

Before correction:

- Mean observed upper bound: 507.754 ms.
- Maximum observed upper bound: 513.799 ms.
- Maximum observation uncertainty: 3.203 ms.

After correction:

- Mean observed upper bound: 513.879 ms.
- Maximum observed upper bound: 516.977 ms.
- Maximum observation uncertainty: 5.771 ms.
- Maximum additional observed delay: 16.977 ms.

All 20 experimental trials passed their functional
acceptance criteria.

These measurements do not establish a guaranteed
real-time deadline or mechanical stopping latency.

## Outstanding requirements

- Atomic communication validation and action acceptance.
- Completion versus timeout concurrency.
- Consistent fault propagation across components.
- Active action verification deadline.
- Local authorization expiration.
- Independent mechanical stop verification.

## Conclusion

Temporal boundary regression: PASS
Full functional regression: PASS
Logical revocation validation: PASS
Physical autonomous execution: NOT AUTHORIZED
