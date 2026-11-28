# Model v1.2 — Lateral yield for misaligned tines

Task brief for the coding agent. Work on a new branch `model/v1.2-lateral-yield` from the v1.1 cutting change (tanh, v0 = 5 mm/s). Do not touch existing scenario defaults. Stop at each STOP.

## Why

Phase 1.6: at the center cell, only 0° and +0.5° entry pass; −0.5° and +1° fail. Real operators succeed on uneven ground where pitch easily varies by 1–2°. At +3° the wall load reached 2–3 kN. Changing transverse stiffness ×0.5–×2 changed forces about ±35% but not outcomes.

Hypothesis: when a tine is not aligned with its passage, the model only lets the passage wall push back elastically (and/or keeps the passage axis fixed), so the lateral load keeps growing with misalignment. Real baled straw yields: the shaft pushes straw aside and the passage reshapes, so lateral load is bounded. This is the same idea as p–y curves for laterally loaded piles in soil: elastic up to a yield line load, then constant.

Expected behavior after the change:
- Aligned entry (0°): almost no change from v1.1.
- Small misalignment (about 1–2°): extra resistance, but insertion can still succeed at realistic speed.
- Large misalignment (5° and more): resistance high enough that the bale is pushed (field: "wrong angle → pushed").

## Step 1 — Document the current lateral model (no code changes)

From `spear_handling/src/EmbeddedSpear.hh` and `docs/spear_material_model.md`, write down as equations:
1. How each embedded shaft segment's lateral offset from its passage is measured (what defines the passage centerline: fixed at entry, tip trajectory, or something else).
2. How lateral offset becomes wall-normal load (stiffness, damping, any cap such as "bearing cap" or local yield).
3. Whether any yield is permanent (does the passage move or widen) or the load springs back.
4. How wall-normal load feeds tine friction (μ × (wall normal + confinement)).

Then, at the center cell, +3°, 1.20 m/s, plot per segment along the shaft: lateral offset, wall load, and whether any existing cap is active. Explain why the existing yield or cap (if any) does not limit the load.

**STOP.** Write `report_v1_2_step1.md`.

## Step 2 — Implement elastic–plastic lateral contact with passage update

Per embedded segment of length ds, in the plane transverse to the shaft:
- Track a plastic offset `d_p` of the passage centerline (2D vector), initialized at zero when material is first cut.
- Elastic offset `d_e = d_total − d_p`.
- Trial line load `q_trial = k_t · d_e + c_t · v_lat` (existing stiffness and damping, per metre).
- Yield check: if `|q_trial| > q_y`, set the line load to `q_y` in the same direction and move the passage: `d_p += (|q_trial| − q_y)/k_t` along that direction (return mapping, elastic–perfectly plastic).
- Wall-normal load for friction uses the resulting line load × ds, as before.
- New parameter `lateral_yield_line_load` `q_y` (N/m), exposed in config. A value of infinity must reproduce v1.1 exactly (regression test).

Unit tests (C++ or Python, whichever the repo uses):
1. Lateral push on one segment: load rises linearly, then flat at `q_y·ds`; unloading leaves a permanent offset.
2. `q_y = ∞` reproduces v1.1 results on the Phase 0.5 center A replay.
3. Bale force balance still closes (RMSE comparable to Phase 0.5).
4. Plastic work is never negative.

**STOP.** Write `report_v1_2_step2.md` with test results.

## Step 3 — Calibration sweep

Center cell (μ_g 0.25, 165 N/tine), 300 kg, A, extended profile.
- `q_y`: 4 levels spanning the range where it starts to bind at +3° (choose from Step 1 data; e.g. 25%, 50%, 75%, 100% of the peak line load seen at +3° in v1.1), plus ∞.
- Angle: −5°, −3°, −2°, −1°, 0°, +1°, +2°, +3°, +5°.
- Speed: 0.20 and 1.20 m/s.
- 5 paired perturbations.

Report for each `q_y`: success count per angle and speed, peak wall load, tine friction, and the angle tolerance (largest |angle| passing 3/5). Plot tolerance vs. `q_y`.

Field-based targets (qualitative, to be confirmed with operators):
- 0° at 1.20 m/s passes.
- ±1° to ±2° passes at 1.20 m/s.
- ±5° fails (bale pushed).

Pick the `q_y` range that meets these targets and say which targets constrain it.

## Step 4 — Check that aligned results did not change

At the 5 boundary cells, 0°, 0.20 and 1.20 m/s, 5 paired perturbations, compare chosen `q_y` vs. v1.1. Aligned outcomes should match within noise.

**STOP.** Write `report_v1_2.md`: mechanism (Step 1), implementation and tests (Step 2), calibration (Step 3), aligned check (Step 4), recommended `q_y` range and what field measurement would pin it down.

## Field measurement that would pin down q_y (for the user)

Push a steel rod or a single fork tine sideways into the face of a bale (or pull an inserted rod sideways) with a force gauge or luggage scale, recording force vs. lateral displacement. The flat part of the curve divided by the embedded length gives `q_y`; the initial slope gives `k_t`.
