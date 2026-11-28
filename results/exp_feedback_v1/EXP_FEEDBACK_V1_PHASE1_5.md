# EXP_FEEDBACK_V1 · Phase 1.5 — Can the simulation reproduce what operators see?

Add-on to `EXP_FEEDBACK_V1.md`. Same ground rules (section 1 of that file): do not change physics without approval, do not change existing scenario defaults, record every assumption, commit after the phase, stop at the end.

## Why this phase

Field experience on the real tractor: **with the right spear angle, just driving forward puts the spear into the bale.** In Phase 1, horizontal entry at 0.20 m/s failed at the center point (μ_g = 0.25, 165 N/tine). Before Phase 2, the simulation must reproduce the field behavior:

- right angle + realistic speed → spear goes in
- wrong angle → bale gets pushed

If it cannot, the speed limit, the tractor's force limit, or the parameter ranges need review.

Phase 1 also showed that pressing down through the tines (action B) never helps in the scanned range, as predicted. B stays in the record as a negative result and is not part of this phase.

---

## Part 1 — Required

### 1.1 Is the simulated tractor force-limited?
Using existing Phase 1 action A runs:
- Plot actual tractor forward speed vs. the 0.20 m/s command from first contact to end.
- Report whether wheel torque, traction, or any drive limit saturates during insertion.
- Report the maximum forward push the simulated tractor can deliver, and compare it to the ~0.5–1.0 kN that insertion needs.
- If the tractor is force-limited, propose a realistic limit with a cited source. **Do not change it without approval.**

### 1.2 Write predictions first
Before any new runs, write `figures/phase1_5_predictions.csv` and commit it:
- **Speed:** near the boundary, insertion is a race. Bale acceleration ≈ (R − μ_g·m·g)/m. Predict, for each cell and speed, whether the spear reaches 0.60 m depth before the bale is pushed 0.60 m.
- **Angle:** predict from the force balance how a tilted spear changes ground normal force (and so ground hold) and tine wall-normal load (and so tine friction). State which sign of angle should help.

### 1.3 Speed screening
- Cells (μ_g, F_cut N/tine): (0.20, 135), (0.25, 135), (0.25, 165), (0.30, 195), (0.35, 225). These lie along the Phase 1 A boundary.
- Max insertion speed: 0.20, 0.40, 0.80, 1.20 m/s.
- Action A, horizontal entry, half bale height.
- The same 5 paired perturbations as Phase 1.
- Total: 5 × 4 × 5 = 100 runs.

### 1.4 Angle screening
- Same 5 cells.
- Spear angle at entry: +5°, +3°, 0°, −3°, −5° (positive = tip up). Keep the angle after contact as in Phase 1 (valves neutral), and log the actual angle.
- Speed 0.20 m/s.
- The same 5 paired perturbations.
- Total: 5 × 5 × 5 = 125 runs (the 0° set can reuse the Phase 1 A runs if inputs match exactly; say so if reused).

### 1.5 Speed × angle at the center point
- Cell (0.25, 165).
- Speed {0.20, 0.40, 0.80} × angle {+3°, 0°, −3°, −5°}.
- The same 5 paired perturbations.
- Total: 3 × 4 × 5 = 60 runs.
- Question: is "right angle + normal speed" enough to succeed here, and does "wrong angle" fail even at higher speed?

### Outputs for Part 1
For every run, same `runs.csv` schema as Phase 1, plus columns `max_speed_cmd`, `entry_angle_cmd_deg`, `actual_speed_mean`, `actual_speed_min`.

Figures:
- `phase1_5_speed.png`: success count / 5 per cell vs. speed.
- `phase1_5_angle.png`: success count / 5 per cell vs. angle.
- `phase1_5_speed_angle.png`: center-point grid.
- `phase1_5_forces.png`: for one success and one failure in each sweep, the force decomposition over time (cutting, tine friction, ground normal, ground friction, bale velocity).
- Predicted vs. observed for every cell.

---

## Part 2 — Housekeeping (do alongside Part 1)

### 2.1 Startup reliability
Phase 1 needed 70 retries across 59 trials, and 3 runs failed. Find the subscription race (drive, valves, material telemetry). Add a readiness handshake. Report retry rate before and after.

### 2.2 B analysis fix
Add a derived column `pressed` (B actually executed the press). In 39 Phase 1 B trials the push limit came before 0.10 m. Recompute Phase 1 B results split by `pressed`.

### 2.3 Cutting gate chatter — proposal only
Phase 1 showed cutting switching off for single 1 ms steps while the bale was still sliding (A: active 95% of sliding steps; B: 69%). Propose a gate with hysteresis, e.g. cutting active if tip advance over the last 10 ms exceeds 1 mm. Test it in a separate branch on one center-point A run. Report cutting duty cycle and jump count before and after. **Do not use it in any grid without approval.**

### 2.4 Two-cylinder load estimate
The lift-only estimate is about 380 N low while driving. Using lift and tilt cylinder effort together, solve for both the vertical and axial fork load. Report RMSE during driving insertion vs. the lift-only estimate.

---

## Report

Write `report_phase1_5.md`:
1. Is the tractor force-limited? What is its real push capacity in the simulation?
2. Speed: which cells switch to success, and did the race prediction hold?
3. Angle: which sign helps, by how much, and does the force decomposition explain it?
4. Center grid: can the simulation reproduce "right angle + normal speed → goes in" and "wrong angle → pushed"?
5. Housekeeping results (2.1–2.4).
6. Recommendation: which speed and angle settings, and which actions, should Phase 2 use.

Commit and stop. Do not start Phase 2.

Total new runs in Part 1: about 285 (fewer if the 0° angle runs reuse Phase 1).
