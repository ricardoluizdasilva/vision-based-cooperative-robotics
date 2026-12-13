# Thymio Cooperative Navigation

Experimental MSc practical project — Universidade Lusófona, December 2026. **Trabalho Thymio Autónomo**, Tópicos em Aprendizagem Automatizada e suas Aplicações.

This project investigates cooperative navigation of heterogeneous mobile robots using overhead computer vision, visual localization, uncertainty-aware motion planning and distributed execution. The physical prototype uses a Thymio 2 Wireless and a Keyestudio KS0223, with Raspberry Pi 5 as the central coordinator and Raspberry Pi 4 as the Keyestudio executor. The objective is to approach assigned objects without collecting them.

## What was demonstrated

Two experimental runs on 13 December 2026 each recorded 30 verified forward movements (19 Thymio, 11 Keyestudio), with supervised segment boundaries. In the LONG-R5 run, the coordinator stopped when no further segment met its conservative motion policy. The final estimated gaps were 23.23 cm and 24.32 cm (corrected object-centre hypothesis). These are not certified physical distances. The 8–12 cm final objective, autonomous heading corrections and an operator-free mission remain unvalidated.

| Result | Thymio | Keyestudio |
|---|---:|---:|
| Verified movements, LONG-R5 run | 19 | 11 |
| Final raw-contact hypothesis (cm) | 19.22 | 20.89 |
| Final corrected-centre hypothesis (cm) | 23.23 | 24.32 |

See [results](docs/RESULTS.md), [experiment catalogue](experiments/EXPERIMENT_CATALOG.csv) and [consolidated report JSON](cooperative-navigation/evidencias/seguranca/v422/exp64_exp66v_long_demo_20261213_192053_825924/summary.json). The count refers to verified successful actions, not to all attempts or a claim that every test passed.

## Repository map

| Component | Purpose |
|---|---|
| [cooperative-navigation](cooperative-navigation/README.md) | Central coordinator, perception, localization, motion planning, experiments and safety supervision |
| [keyestudio-ks0223](keyestudio-ks0223/README.md) | Raspberry Pi 4 distributed execution, communication and motor interfaces |
| [thymio-autonomo](thymio-autonomo/README.md) | Historical Thymio development baseline V308 |
| [Architecture](docs/ARCHITECTURE.md) | Physical deployment, software structure and control loop |
| [Communication](docs/COMMUNICATION.md) | Distributed communication topology, protocol and verification sequence |
| [Reproducibility](docs/REPRODUCIBILITY.md) | Source integrity and offline verification |
| [Safety and limitations](docs/SAFETY.md) | Scope, known failures and release boundaries |
| [Development timeline](experiments/DEVELOPMENT_TIMELINE.md) | Experimental development and milestones |
| [Source provenance](provenance/SOURCE_VERSIONS.md) | Source snapshots and SHA256 manifest |

The original component directory layouts are preserved. This is a selected academic snapshot, not an import of the private Git histories. Some raw camera acquisitions and large telemetry logs are omitted. Full installation and hardware reproduction from this snapshot alone have not been independently established. The academic report is submitted directly to the lecturer and is not included in this repository. Internal presentation materials are likewise excluded.

## Research and technical approach

- ArUco fiducials support robot pose estimation; YOLO provides object detections. Class detections are not proof of object identity or of metric geometry.
- Calibrated overhead imaging and elevated-marker compensation map observations to arena coordinates.
- A central planner evaluates candidate forward actions against conservative geometric constraints, then distributes bounded commands and verifies the result using fresh feedback.
- Heartbeats, persistent execution state and stationary checks support interruption handling. An unknown or unverified action must not be replayed automatically.
- The physical baseline performs sequential supervised actions; it is not a general collision-free autonomous navigation guarantee.

## Academic use and licensing

The project is provided for academic evaluation. Third-party code, models, images and other material retain their respective rights and licence conditions. A blanket repository-wide licence must not be inferred from this notice. Publication and reuse permissions must be checked before release.
