# Architecture

The physical experimental arena is 100 × 130 cm. An overhead IMX500 camera on the Raspberry Pi 5 supplies observations; the Thymio is controlled via its wireless interface and the Keyestudio via the Raspberry Pi 4. Marker IDs 0 and 1 designate the respective robots. The Coca-Cola object is assigned to robot 0 and the cup to robot 1 in the reference experiment.

```mermaid
flowchart TD
  C[IMX500 camera] --> P[Perception: ArUco and YOLO]
  P --> L[Metric localization and scene hypotheses]
  L --> M[Candidate planning and segment budget]
  M --> S[Conservative supervisor S0]
  S -->|Admissible and operator-reviewed| D[Pi5 coordinator]
  D --> T[Thymio wireless executor]
  D -->|TCP via SSH tunnel in reference setup| K[Pi4 Keyestudio executor]
  T --> F[Motion and stop feedback]
  K --> F
  F --> L
  S -->|No admissible action| Z[Preventive stop]
  F --> E[Experimental evidence]
```

## Physical deployment

![Physical architecture: IMX500, Pi5, Thymio wireless interface and Pi4 Keyestudio executor](figures/physical.png)

*Figure 1 — Physical deployment of the experimental prototype (Portuguese labels). The overhead camera is connected to Pi5; Pi4 controls the Keyestudio motor interface. Local power isolation remains independent of network communication.*

See [communication architecture](COMMUNICATION.md) for the network topology and message exchange.

## Control lifecycle

Preflight acquires the current scene while robots are stationary. Preview evaluates a bounded segment; the operator reviews the imagery and unresolved detections. Only the original guarded executors dispatch physical actions. Fresh observations and execution state are checked following each motion; the peer robot can remain stationary. The coordinator recalculates the next segment from current observations. At the end, a conservative stop is reported if no further segment is admissible.

## Implementation map

- Central localization: `cooperative-navigation/src/navigation/localization_v422.py`.
- Safety: `cooperative-navigation/src/navigation/conservative_supervisor_v422.py`.
- Live preflight: `cooperative-navigation/scripts/run_exp66t_r1_preflight_v422.py`.
- Physical segment coordinators: `run_exp66v_r1_coordinator_v422.py`, `run_exp66v_r2_coordinator_v422.py`, `run_exp66v_r2_1_coordinator_v422.py` (same scripts directory).
- Historical recovery launcher: `cooperative-navigation/scripts/run_exp66v_long_r5_mission_v422.py`.
- Distributed server: `keyestudio-ks0223/scripts/run_exp66l_server_v422.py`.

The included historical and candidate scripts have different validation status. Their inclusion documents the development process; it does not authorize hardware execution.
