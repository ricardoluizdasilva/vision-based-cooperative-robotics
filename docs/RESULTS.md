# Experimental results — 13 December 2026

## LONG-R5 reference run

| Segment | Thymio | Keyestudio | Accumulated |
|---|---:|---:|---:|
| R1 | 1 | 1 | 2 |
| R2 | 5 | 5 | 12 |
| R2.1 | 5 | 5 | 22 |
| R2.1 | 5 | 0 | 27 |
| R2.1 | 3 | 0 | 30 |
| Final preflight | 0 | 0 | 30 |

Final state: `CONSERVATIVE_STOP_NO_ADMISSIBLE_SEGMENT`, `ERROR: None`, with totals `{'0': 19, '1': 11}`. A conservative stop is a valid termination of the experiment, not evidence that the final target distance was achieved.

| Metric | Thymio | Keyestudio |
|---|---:|---:|
| Final marker centre X (cm) | 22.3819 | 73.0771 |
| Final marker centre Y (cm) | 53.7886 | 52.6267 |
| Final heading estimate (degrees) | 91.1702 | 89.8961 |
| Raw-contact gap hypothesis (cm) | 19.2211 | 20.8863 |
| Corrected-centre gap hypothesis (cm) | 23.2252 | 24.3197 |

The raw and corrected hypotheses are not uncertainty confidence intervals. The object geometry was not certified by the final preflight. Do not equate repeatability of camera observations with absolute accuracy.

## Traceable evidence

- [Consolidated LONG-R5 summary](../cooperative-navigation/evidencias/seguranca/v422/exp64_exp66v_long_demo_20261213_192053_825924/summary.json): SHA256 `d939eecef86fae1bad304d73fcab9f7ab8e54b46c3d061c4545eeff7160ef998`.
- [Final preflight](../cooperative-navigation/evidencias/seguranca/v422/exp64_exp66t_preflight_20261213_192740_284900/summary.json): SHA256 `49b05f0ae4574047fc493287cc81cc737a6fc40272a87940e54fbfb6c351e0ae`.
- The experiment catalogue lists individual segment reports and startup failures where recorded. Some source evidence may be excluded by publication review.

The earlier segmented run also recorded 30 verified movements. The two runs demonstrate repeatability of the observed outcome in the tested setup, not a statistically established reliability rate. The reference run involved operator confirmations and recovery from startup failures. No claim is made of uninterrupted autonomous execution.
