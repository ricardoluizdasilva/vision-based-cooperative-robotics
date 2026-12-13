# V420.4.5c — Uncertainty-Aware Cooperative Navigation

## Date

2026-12-08

## Status

Experimental simulation baseline.
Physical cooperative navigation is not authorized.

## Previous baseline

V420.4.5b
Commit: 66f33671d8f918c1a322a8e264cee08609b96b1e

## Objectives

- Improve cooperative navigation robustness.
- Introduce spatial localization uncertainty.
- Separate estimated poses from simulation ground truth.
- Reduce oscillatory motion.
- Replan after each incremental action.
- Adapt object approach goals to uncertainty.
- Preserve the existing safety architecture.

## EXP58B — Geometric investigation

Historical scene comparison:

- Three-reference global RMSE: 6.134 cm.
- Four-reference global RMSE: 2.071 cm.
- Relative improvement: approximately 66.24%.
- Four-reference maximum observed error: 2.513 cm.

Independent planar holdout:

- D_standard local homography RMSE: 1.11515 cm.
- Maximum observed error: 1.38134 cm.
- Center control error: 0.42245 cm.
- Camera reference drift RMS: 3.20950 pixels.
- Geometry acceptance criteria: NOT MET.

The geometric candidate remains experimental.
Elevated robot marker localization is not validated.

## EXP59B — Experimental uncertainty

Bilinear interpolation of measured planar bias vectors.
Synthetic continuation outside the sampled rectangle.
Random bounded position and heading perturbations.
Empirical resampling of measured robot motion components.

All component validation checks passed.

Interpolated center bias: 0.146732 cm.

The interpolated field is not a certified physical
localization error model.

## EXP59C/D — Predictive cooperative navigation

Ideal simulation comparison:

| Metric | Adaptive | Predictive |
| --- | ---: | ---: |
| Thymio actions | 162 | 40 |
| Keyestudio actions | 41 | 41 |
| Total actions | 203 | 81 |
| Thymio distance cm | 127.5115 | 55.3730 |
| Thymio final error cm | 1.9888 | 1.3645 |
| Keyestudio final error cm | 1.1296 | 1.1296 |
| Nominal motion time s | 85.1 | 24.1 |
| Model margin violations | 0 | 0 |

Predictive action selection substantially reduced
Thymio angular oscillations.

## EXP59E — Perception fusion

Nine simulated stationary observations.
Arithmetic mean of position coordinates.
Circular mean of heading.

Sixty Monte Carlo executions.

| Position perturbation | Predictive | Fusion 9 |
| --- | ---: | ---: |
| 0 cm | 10/10 | 10/10 |
| 1 cm | 6/10 | 9/10 |
| 2 cm | 0/10 | 6/10 |

Global success:

- Predictive: 16/30.
- Fusion: 25/30.
- Improvement: 30 percentage points.

## EXP59E — Dynamic approach goals

Ninety additional Monte Carlo executions.

| Perturbation | Original fixed | Central fixed | Central dynamic |
| --- | ---: | ---: | ---: |
| 1 cm | 9/10 | 9/10 | 9/10 |
| 2 cm | 6/10 | 9/10 | 9/10 |
| 3 cm | 0/10 | 0/10 | 6/10 |

Selected experimental configuration:

- Centralized initial robot positions.
- Predictive action selection.
- Nine-observation simulated fusion.
- Dynamic approach goals.
- Sequential robot execution.
- Goal tolerance: 2 cm.

Results for selected configuration:

- Successful missions: 24/30.
- Controller-completed missions: 30/30.
- Ground-truth goals reached: 54/60.
- Minimum observed robot separation: 41.9348 cm.
- Required modeled separation: 27.9227 cm.
- Modeled margin violations: zero.

Six completed missions failed the true accuracy criterion.

Monte Carlo executions reuse some seeds and control
configurations. They are not 150 independent physical
experiments.

## EXP59F — Four-reference integration preparation

Experimental localization variants created for:

- Continuous robot localization.
- Static robot localization.
- Object localization.
- Mission initialization.

Reference IDs: 10, 11, 12, 13.

A separate simulation safety configuration requires
all four references.

Missing-reference rejection tests passed.
Stale-perception rejection at 501 ms passed.
Previous simulation safety limits preserved.

The new mission initializer remains Keyestudio-oriented.
Physical cooperative execution is not implemented
by this initializer.

## Regression validation

- Nine Python files compiled successfully.
- Ruff: all checks passed.
- Existing regression suite: 302/302 passed.
- Regression suite executed twice.
- Latest runtime: 9.846 seconds.
- Git integrity checks passed.

Existing regression tests are not a substitute
for dedicated automated tests of the new components.

## Limitations

- Physical localization acceptance criteria not met.
- Elevated robot markers require independent validation.
- Empirical motion samples are limited to three per action.
- Simulated observations assume independent random errors.
- Systematic localization bias is not removed by averaging.
- Object positions are synthetic in EXP59 simulations.
- Dynamic goals change the evaluated approach coordinates.
- Final object-facing orientation is not validated.
- Modeled circular footprints do not establish physical
  swept-region safety.
- Live perception fusion is not integrated.
- The 500 ms temporal authorization must be preserved.
- Cooperative physical execution remains pending.
- No physical movement authorization is granted.

## Next milestone

V421 — supervised physical cooperative navigation.

Required next steps:

1. Verify Raspberry Pi 4 integrity and power supply.
2. Validate four-reference live localization.
3. Validate elevated robot positions and headings.
4. Integrate stationary perception fusion.
5. Preserve fresh-observation temporal authorization.
6. Connect cooperative decisions to supervised executors.
7. Validate individual physical actions and stopping.
8. Execute a sequential cooperative mission only
   after the required physical safety checks pass.
