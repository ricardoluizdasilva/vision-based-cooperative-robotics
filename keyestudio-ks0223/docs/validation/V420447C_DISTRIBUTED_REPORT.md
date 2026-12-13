# V420.4.4.7c - Final Distributed Regression

Date: 2026-12-08

## Reference implementations

Raspberry Pi 4:
- Version: V420.4.4.7b.4
- Commit: e7d2f1af3c31b5e6d67d6b7e293f662bdcb1521c
- Regression: 585 tests and 59 subtests passed.

Raspberry Pi 5:
- Version: V420.4.4.6b
- Commit: 6b3b160
- Previous selected regression: 73 tests passed.

## EXP56A - Full distributed model mission

Result: PASS.

- Simulated actions: 59.
- Verified actions: 59.
- KRCP requests: 126.
- Final X: 59.690926859229755 cm.
- Final Y: 73.3372027054327 cm.
- Final heading: 45.03738461787462 degrees.
- Final position error: 1.8164033542661688 cm.
- Mean RTT: 6.319224444444444 ms.
- Maximum RTT: 16.727765 ms.
- Duration: 0.8480872060026741 seconds.
- Supervisor cycles: 41.
- Mission completed without fault.

## EXP56B - Heartbeat loss

Result: PASS.

- Fault: COMMUNICATION_TIMEOUT.
- Supervisor cycles: 26.
- Post-fault action rejected.
- Client instance reconnection blocked.

An initial connection reset occurred because the server
was not running. The repeated experiment passed.

## EXP56C - Active verification expiration

Safety mechanism: PASS.

- Fault: ACTION_VERIFICATION_EXPIRED.
- Supervisor cycles: 99.
- Revoked command identifier preserved.
- No active action after revocation.

The client encountered a race between STATUS observation
and the following heartbeat request.

Server evidence confirmed the expected revocation.

## EXP56C.2 - Late verification rejection

Result: PASS.

- Heartbeats accepted during action: 17.
- Supervisor cycles: 99.
- Fault: ACTION_VERIFICATION_EXPIRED.
- Revoked command:
  e24403fe2ae84b2491316a04dd2c30c3
- Late MISSION_VERIFY rejected.
- Client fault latched.
- Completed pulses: 0.

## EXP56D - Post-completion heartbeat

Result: PASS.

- Completed mission history preserved.
- Mission fault reason: null.
- Post-completion fault: HEARTBEAT_REJECTED.
- Supervisor fault: HEARTBEAT_REJECTED.
- Late heartbeat rejected.

## EXP56E - Abrupt client termination

Result: PASS.

- Injection: SIGKILL into experimental client.
- Client exit code: 137.
- Verified simulated actions: 1.
- Supervisor cycles: 149.
- Fault: COMMUNICATION_LOST.
- Active command: null.
- Pending authorization: false.

## Overall result

All five planned distributed experiments passed.

Physical commands sent: 0.
Mock motor move calls: 0.
Physical navigation authorization: false.

## Limitations

The experiments validate distributed logical behavior
with simulated hardware.

They do not establish hard real-time guarantees,
absence of all race conditions, mechanical stopping
performance, or physical navigation safety.

Physical autonomous execution remains unauthorized.
