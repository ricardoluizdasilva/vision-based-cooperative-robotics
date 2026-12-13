# V420.4.4.6b - Test Architecture and Regression Report

Date: 2026-12-08

## Reference baseline

- Original baseline: c68fc2a
- Previous release: V420.4.4.5b
- Previous release commit: 807d6af

## Previous regression

- Collected tests: 964
- Passed: 711
- Failed: 253
- Passed subtests: 59
- New failing identifiers relative to baseline: 0

## Root cause analysis

Concrete unittest.TestCase classes were inherited by
specialized test classes with different setup contracts.

Pytest collected inherited test methods independently
of the original unittest load_tests discovery contracts.

Observed incompatibilities included:

- Duplicate safety initialization.
- Duplicate supervisor startup.
- Incompatible protocol state expectations.
- Incompatible communication freshness conditions.

The original executor tests passed independently.

The 94 locally defined tests in the 12 affected modules
also passed independently.

## Refactoring

Reusable setup and helper methods were separated from
concrete test cases.

Explicitly reused test scenarios were preserved as
shared scenario helpers.

A dedicated TCP test was added to verify movement
rejection without an active lifecycle supervisor.

No safety protections were relaxed.

## Test definition audit

- Original definitions: 527
- Preserved definitions: 527
- Missing definitions: 0
- New definitions: 1
- Current definitions: 528
- Defined but not collected: 0
- Collection result: 539 tests

The reduction in collected tests is consistent with
removal of inherited test executions.

Definition preservation does not establish complete
behavioral equivalence across all removed contexts.

## Final regression

- Collected tests: 539
- Passed: 539
- Failed: 0
- Passed subtests: 59
- Duration: 18.71 seconds
- Pytest exit code: 0

## Static analysis

- Tool: Ruff 0.17.6
- Import organization: corrected
- Unused imports: corrected
- Long class declarations: corrected
- Final result: PASS for the checked test modules

## Production code preservation

Tracked files under src/, scripts/ and config/
were verified unchanged relative to commit 807d6af.

## Remaining safety requirements

- Autonomous mission concurrency validation.
- Direct measurement of server-side revocation latency.
- Independent mechanical stop verification.
- Integration of visual feedback into physical execution.

## Conclusion

Test definition audit: PASS
Refactored regression: PASS
Static analysis: PASS
Physical autonomous execution: NOT AUTHORIZED

The result represents a correction of the test
architecture, not the repair of 253 independent
production defects.
