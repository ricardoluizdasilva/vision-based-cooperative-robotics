# Keyestudio KS0223 - Autonomous Robot

## Academic Project

Robotics and Computer Vision
Master's Degree in Artificial Intelligence.

## Objective

Development of an autonomous mobile robot based
on the Keyestudio KS0223 Smart Car Kit, integrated
into a cooperative multi-robot navigation system.

## Current Baseline

**V404 - Local Executor and Remote Physical Validation**

Development completed on 2026-12-05.
Repository consolidation on 2026-12-06.

The local executor has completed technical bench
validation. Full cooperative autonomous navigation
remains pending.

## System Architecture

- Raspberry Pi 5 central coordinator.
- Sony IMX500 global perception camera.
- External localisation using ArUco markers.
- A* path planning.
- Thymio II Wireless.
- Keyestudio KS0223 with Raspberry Pi 4.
- Local command execution and safety supervision.

## Hardware

- Raspberry Pi 4 Model B Rev 1.4.
- 8 GB RAM.
- 32 GB microSD.
- Keyestudio KS0223 motor driver.
- ArUco marker ID 1.
- Battery-powered mobile platform.

## Software Environment

| Component | Version |
|---|---|
| Architecture | ARM64 |
| Python | 3.13.5 |
| GPIO compatibility layer | rpi-lgpio 0.6 |
| Virtual environment | .venv |

Historical environment details are preserved in
docs/V402_SETUP.md.

Current environment inventories are available
in docs/environment/.

## Architecture of the Local Executor

- Motor controller.
- Timed movement executor.
- Command protocol.
- Robot state machine.
- Communication server.
- Watchdog.
- Guarded executor.
- Independent power monitoring.
- Safety executor.
- Movement timing instrumentation.

## Experimental Validation

| Metric | Result |
|---|---:|
| Automated tests | 200/200 |
| Completed remote physical experiments | 10/10 |
| Fundamental movements | 4/4 |
| Checks in successful executions | 298/298 |
| STOP cancellation | 24/24 |
| Disconnection cancellation | 33/33 |
| Heartbeat timeout | 30/30 |

Accumulated observations across two documented
physical sessions:

- Supervision cycles: 296303.
- Power monitoring samples: 15163.

Internal software cancellation latency:

- STOP to PWM zero: 0.673954 ms.
- Disconnection to PWM zero: 0.551566 ms.

These measurements are software observations,
not independent electrical or mechanical measurements.

Failed attempts remain preserved in the evidence.

## Repository Structure

    src/          Executor implementation
    scripts/      Execution and validation programs
    config/       Hardware and executor configuration
    tests/        Automated regression tests
    clients/pi5/  Remote Raspberry Pi 5 clients
    evidencias/   Experimental evidence
    docs/         Technical documentation

## Documentation

- docs/V402_SETUP.md
- docs/V402_VALIDATION_REPORT.md
- docs/V403_HARDWARE_INTEGRATION.md
- docs/V403_VALIDATION_REPORT.md
- docs/V403_INCIDENT_REGISTER.md
- docs/V404_VALIDATION_REPORT.md
- docs/V404_INCIDENT_REGISTER.md
- docs/COMMUNICATION_PROTOCOL.md
- docs/GPIO_MAPPING.md
- docs/V404_ARCHITECTURE.md
- docs/V404_SAFETY_AND_LIMITATIONS.md
- docs/V404_REPRODUCIBILITY.md

## Related Projects

Thymio autonomous navigation:

https://github.com/ricardoluizdasilva/thymio-autonomo

Cooperative navigation coordinator:

https://github.com/ricardoluizdasilva/cooperative-navigation

## Safety

Technical bench validation does not constitute
a physical safety certification.

The motor controller must remain disabled until
the operational conditions have been verified.

The central cooperative mission requires additional
safety supervision and visual closed-loop validation.

## Next Integration Stage

V407.1 - Central Safety Supervisor.

The coordinator is developed in the independent
cooperative-navigation repository.
