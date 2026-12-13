# Distributed communication architecture

The reference V422 setup uses a Raspberry Pi 5 central coordinator and a Raspberry Pi 4 executor. The Thymio uses its USB wireless interface. The Keyestudio executor communicates with the coordinator over TCP forwarded through an SSH tunnel in the reference installation. The local executor retains its own stopping and monitoring responsibilities.

## Network topology

![Communication topology](figures/network.png)

*Figure 1 — Communication topology (Portuguese labels). The loopback endpoints shown are the reference experimental configuration, not externally exposed network addresses.*

## Protocol lifecycle

![Logical sequence of distributed action and verification](figures/sequence.png)

*Figure 2 — Logical sequence of a remote action. This is a conceptual view of the validated communication mechanism; it is not a wire trace and does not specify every exchange or timeout.*

The R2.1 coordinator checks remote health and stationary state. A remote action requires a fresh challenge, a valid scene observation and a unique command identifier. A successful response must confirm that the executor is stopped and disarmed; a new observation is then used to verify the result. The `VERIFY` exchange is distinct from the original action response. A segment finishes only after the stationary checks and a consistent `COMPLETE` response. For the Thymio, persistent execution state also supports recovery of missing wireless events. An unknown action must not be replayed automatically.

| Message | Responsibility |
|---|---|
| `HEARTBEAT` | Check remote health and communication |
| `CHALLENGE` | Obtain a time-bounded authorization for a remote action |
| `ACTION` | Dispatch a guarded, identified action |
| `VERIFY` | Confirm a result using fresh post-stop visual feedback |
| `COMPLETE` / `STOP` | Complete the segment or terminate on an unsafe or unknown condition |

## Source references

- [R2.1 physical coordinator](../cooperative-navigation/scripts/run_exp66v_r2_1_coordinator_v422.py)
- [EXP66L server](../keyestudio-ks0223/scripts/run_exp66l_server_v422.py)
- [Persistent Thymio adapter](../cooperative-navigation/scripts/thymio_persistent_exp66s.py)
- [Safety and limitations](SAFETY.md)
- [Experimental results](RESULTS.md)

The diagrams describe the supervised experimental baseline, not a fully autonomous or certified safety system. The physical executors remain unchanged. This documentation does not authorize hardware motion.
