# V404 - Local Executor Architecture

## Objective

Provide a local execution layer for timed motor
commands received from the Raspberry Pi 5 coordinator.

## Main Components

| Component | Implementation |
|---|---|
| Communication protocol | src/communication/protocol.py |
| Communication server | src/communication/server.py |
| Motor controller | src/hardware/motors.py |
| Local executor | src/control/executor.py |
| Guarded executor | src/control/guarded_executor.py |
| Safety executor | src/control/safety_executor.py |
| Watchdog | src/control/watchdog.py |
| Power monitoring | src/control/power_monitor.py |
| State machine | src/control/states.py |
| Movement telemetry | src/movement_trace.py |

## Logical Architecture

    Raspberry Pi 5
          |
          | SSH forwarding / TCP
          v
    Communication Server
          |
    Command Protocol
          |
    Safety Supervision
          |
    Local Executor
          |
    Motor Controller
          |
    Keyestudio Motors

Supporting components:

- Watchdog.
- PowerMonitor.
- Guarded executor.
- Robot state machine.
- Movement telemetry.

This diagram represents logical responsibilities,
not an exact class dependency graph.

## Remote Communication

The experimental configuration uses a TCP server
on the Raspberry Pi 4, accessed from the Raspberry
Pi 5 through SSH forwarding.

Remote validation clients are preserved in:

    clients/pi5/scripts/

Corresponding experimental evidence is preserved in:

    evidencias/client_pi5/

## Integration Boundary

The Raspberry Pi 4 executes local motor commands.

External perception, ArUco localisation, object
detection and trajectory planning are responsibilities
of the Raspberry Pi 5 coordinator.

## Current State

Local execution and remote physical bench tests
have been completed.

Cooperative navigation remains a subsequent stage.
