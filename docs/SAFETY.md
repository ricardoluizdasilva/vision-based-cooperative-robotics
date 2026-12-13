# Safety, scope and limitations

This research prototype is not a certified safety system. Physical motion requires the original validated hardware, geometry, bounded motion policy and local supervision. Use the included source for inspection and offline tests first. Do not run physical candidates, bench scripts or old revisions merely because they appear in this repository.

Reference tests required stationary robots at segment boundaries, reviewed current images, a contained level arena, a verified clear corridor of at least 10 cm including stopping, independent immediate motor power cutoffs, battery protection, no people or animals in the movement area, and no competing motor controller. Pi4 USB-C power was disconnected for the physical configuration. If any condition is not met, stop rather than continue. No automatic replay of ambiguous actions is permitted.

The original supervisor S0 is conservative. Neither its margins nor geometry uncertainty should be reduced merely to obtain a better result. A new physical release requires validation of object geometry, absolute localization, motion and stopping bounds, orientation, and the complete corridor. The final 8–12 cm objective has not been achieved in the reference run.

Known operational issues included exact confirmation text mismatches, server connection timeouts, an incompatible server pulse budget, missing environment paths after a restart, and recovery restrictions. The LONG-R5 run recovered documented zero-action startup failures; it is not a generic safe recovery mechanism for arbitrary faults or new missions. Some Thymio wireless events were missing and reconciled using persistent state before subsequent actions.
