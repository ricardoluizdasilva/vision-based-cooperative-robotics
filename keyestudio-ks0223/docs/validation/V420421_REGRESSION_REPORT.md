# V420.4.2.1 - Differential Regression Report

## Baseline

- Commit: c68fc2a
- Total tests: 856
- Passed: 603
- Failed: 253
- Passed subtests: 59
- Duration: 34.16 seconds

## Autonomous authorization model

- Commit: 4dacf40
- Tag: V420.4.2.1
- Total tests: 873
- Passed: 620
- Failed: 253
- Passed subtests: 59
- Duration: 38.53 seconds

## Differential validation

- New tests: 17
- New tests passed: 17
- New failing test IDs: 0
- Previously failing test IDs: 253
- Failure set comparison: IDENTICAL
- Targeted regression: 90 passed, 7 subtests passed
- Static analysis: PASS

## Known technical debt

The existing test suite contains inherited test cases
executed under different setup conditions and protocol
policies.

Observed failure categories:

- Duplicate safety initialization
- Incompatible protocol state expectations
- Communication freshness requirements
- Supervisor lifecycle conflicts
- Incompatible remote state transitions

Test inheritance is the leading suspected root cause.
Further inspection and refactoring remain necessary.

## Conclusion

The autonomous authorization model introduced no new
observed test failures relative to the tested baseline.

Full regression remains FAILED because of pre-existing
test failures.

Physical autonomous execution remains disabled.

Model validation: PASS
Differential regression: PASS
Full regression: FAIL
Physical execution validation: PENDING
