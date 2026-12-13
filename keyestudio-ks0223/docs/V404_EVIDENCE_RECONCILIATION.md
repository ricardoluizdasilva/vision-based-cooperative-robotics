# V404 - Experimental Evidence Reconciliation

Date: 2026-12-06

## Raspberry Pi 5 Client Integration

The three remote validation programs preserved in
clients/pi5/scripts/ were compared with the original
programs on the Raspberry Pi 5.

All three SHA-256 hashes matched.

## Experimental Evidence

Twelve original Raspberry Pi 5 evidence files
were compared with the copies on the Raspberry Pi 4.

Eleven files matched exactly.

One file differed:

V404_remote_cancellation_summary.log

## Investigation

The Raspberry Pi 4 version contains 105 lines.

The Raspberry Pi 5 version contains 79 lines.

The comparison established that the difference
concerns the outcome of the heartbeat validation.

The Raspberry Pi 5 version ends with:

    [FAIL] Recoverable communication fault

The Raspberry Pi 4 version contains the successful
heartbeat validation with:

- Checks: 30.
- Passed: 30.
- Failures: 0.
- RESULT: FUNCTIONAL PASS.

The observations are consistent with incident
V404-INC-003.

## Preservation Decision

Both versions are retained without modification.

Successful summary:

    evidencias/client_pi5/
    V404_remote_cancellation_summary.log

Original Raspberry Pi 5 failed summary:

    evidencias/client_pi5/
    V404_remote_cancellation_summary_attempt01_FAIL_pi5.log

## Conclusion

All three original client programs and all twelve
original Raspberry Pi 5 evidence files are preserved.

The unsuccessful attempt is retained as part of
the experimental history.

No evidence was deleted or overwritten.

The root cause of the initial failure remains
undetermined.
