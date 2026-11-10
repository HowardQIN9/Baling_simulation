# Insertion using neutral hydraulic controls

`insertion_experiment.py` records `control_mode=neutral_during_insertion_v1`.
Material settings are unchanged. A/B/C labels refer to operator actions:

- A: align horizontal; neutral lift and tilt while driving.
- B: align downward 5 degrees; neutral lift and tilt while driving.
- C: same initial angle as B; shallow entry to approximately 0.15 m; stop and verify vehicle speed below 0.01 m/s for one second; lower boom using valve -0.06 until total downward material force reaches `--preload`; return to neutral for one second, then drive with both valves neutral.

The preload value (default 300 N) is a total force threshold, not additional force above B and not maintained during insertion. If the entry force already meets it, no lowering is commanded; the report records this explicitly. After reaching the threshold, force relaxation does not restart lowering. Tilt is neutral during preload: world angle may change as the boom moves. Valve lag can cause overshoot; force and angle are measured, not assumed exact.

Neutral uses the existing pressure-limited hydraulic holding model, not a direct joint pose lock or float mode. Initial alignment alone tracks height and angle. No descending-line trajectory or continuous force servo runs during driving. Existing displacement, tilt, lift and timeout limits remain. No force peak stop is added.

Trajectory `diagnostics.applied_lift_valve` and `applied_tilt_valve` are the previous commands producing the sampled state; initial-angle difference remains diagnostic only. Height/angle control errors are null after alignment. `preload_lowering_commanded`, entry force, threshold force and force after neutral settling distinguish actual lowering from force already present at entry.

These runs use different controls from earlier path-following runs; do not mix them as matched parameter comparisons.


Neutral holding now uses the opt-in pressure-limited spring/damper described in
[reactive experiments](reactive_handling_experiments.md#independent-recovery-actions-and-neutral-holding-2026-11-06-update).
It holds relative joint angle approximately, not world shaft angle. D can select
boom or front tilt recovery independently; C remains boom-only.
