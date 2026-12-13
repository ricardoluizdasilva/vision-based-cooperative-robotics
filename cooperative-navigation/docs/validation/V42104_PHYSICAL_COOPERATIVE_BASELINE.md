# V421.0.4 — Physical Cooperative Navigation Baseline

Date: 2026-12-09

## Architecture

- Raspberry Pi 5 central coordinator.
- Sony IMX500 camera and ArUco localization.
- Thymio 2 Wireless with local ASEBA execution.
- Raspberry Pi 4 Keyestudio KS0223 controller.
- Distributed TCP communication over SSH.
- Sequential cooperative execution.
- Goal-directed planning with visual feedback.
- Per-action temporal authorization.
- Motor stop verification and fault latching.

## Experimental results

- Six-action physical cooperative integration: PASS.
- Goal-directed physical movement attempts: 33.
- Fully validated goal-directed actions: 31.
- Mission completed across three sessions.
- Final session: 10/10 actions validated.
- Estimated goals reached: 2/2.
- Final estimated goal distances:
  - Thymio: approximately 0.919 cm.
  - Keyestudio: approximately 1.046 cm.
- Existing coordinator regression suite: 302 tests passed.

## Independent physical measurements

| Robot | Target | Measured clearance |
|---|---|---:|
| Thymio | Cup | 30 cm |
| Keyestudio | Coca-Cola | 24 cm |

Physical approach quality remains unsatisfactory.

## Limitations

- Experimental localization accuracy.
- Excessive physical clearance from target objects.
- Low effective navigation speed.
- Fixed-duration movement pulses.
- Forward-only cooperative physical mission.
- Manual recovery between mission sessions.
- Full uninterrupted mission not yet demonstrated.
- Safety margins are experimental, not certified.
- External legacy Thymio controller dependency.

## Reproducibility

The operational localization uses:

- config/geometry_v421_corrected_100x130.json
- config/robots/kinematics_v421_corrected.json

The legacy Thymio controller is located outside this repository.
Its exact revision and external calibration dependencies must
be recorded for complete reproducibility.

## Next development stage

V421.0.5:

- Dynamic object approach geometry.
- Measured marker-to-front offsets.
- Approximately 10 cm physical target clearance.
- Local validation of the approach region.
- Preservation of existing safety protections.

V422:

- Adaptive velocity.
- Longer movement segments.
- Improved movement fluidity.
- Continuous visual feedback during motion.
