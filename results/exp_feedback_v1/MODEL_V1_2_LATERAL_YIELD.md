# Model v1.2 — Lateral yield for misaligned tines (revised after Step 1)

Task brief for the coding agent. Branch `model/v1.2-lateral-yield` from v1.1 (tanh cutting, v0 = 5 mm/s). Do not touch existing scenario defaults. Stop at each STOP.

**Priority note (2026-11-27):** the control strategy is to keep the tines aligned with the direction of travel ("align first"). This model work is about fidelity: small real-world errors (about 1–2°) should not cause near-certain failure in simulation. Do Step 2a (parameter sweep, no code change) first; Step 2b only if needed and approved.

## What Step 1 found
- The model **already has** permanent local crushing (per-direction clearance growth) and a bearing cap q_b = 5,000 N/m (per-direction q_w = 3,902 N/m, yield offset q_w/k_t = 19.5 mm).
- At +3°, 1.20 m/s, the max offset was 13.8 mm, so **neither the cap nor crushing ever activated** (0 of 1,341 steps). The load is purely elastic: line load ≈ k_t × offset (200,000 × 0.0138 ≈ 2,760 N/m).
- A tilted tine on a straight path leaves its passage by roughly (distance behind the tip) × sin θ, so elastic wall load per tine grows like k_t·sinθ·L²/2 (≈ 840 N per tine at 3°, 0.4 m; measured ≈ 630 N). Summed over 4 tines → 2.5 kN wall load → 1.08 kN tine friction → bale pushed.
- Conclusion: the problem is not a missing yield mechanism but a **yield threshold far above the offsets a few degrees of misalignment produce**.
- Side note: passage state resets after full withdrawal, so re-entering the same hole is treated as virgin material. Relevant later for repeated insertion and the retry recovery.

## The constraint: the same cap also carries the bale during lift
During lift, the tines hold the bale through the same wall loads. Bale weight per metre of covered tine (4 tines × 0.6 m = 2.4 m):

| Bale mass | Needed resultant per metre |
|---|---|
| 340 kg (dry, 750 lb) | ~1,390 N/m |
| 408 kg (typical, 900 lb) | ~1,670 N/m |
| 590 kg (wet, 1,300 lb) | ~2,410 N/m |

Earlier experiments used 300 kg (~1,230 N/m), which is lighter than a dry straw bale.

Yield offset → q_b (q_b = k_t·δ_y·α / sin(π/16), α = 4/16):

| Yield offset δ_y | q_w (N/m) | q_b (N/m) |
|---|---|---|
| 1 mm | 200 | 256 |
| 2 mm | 400 | 513 |
| 5 mm | 1,000 | 1,281 |
| 10 mm | 2,000 | 2,563 |
| 19.5 mm (current) | 3,902 | 5,000 |

A low q_b makes small misalignments tolerable, but below ~1,400–2,400 N/m the tines may crush down through the bale during lift. Real baled straw likely does both because it **hardens as it compacts**: it yields early under light sideways plowing, but the compacted straw under a loaded tine gets much stiffer.

## Step 2a — Sweep the existing q_b (no code change)
**2026-12-08: postponed.** Run this only after the axial calibration in [A1 plan v2](A1_PLAN_V2.md) (it becomes step 5 there, in a reduced form).

Center cell (μ_g 0.25, 165 N/tine), A, extended profile, 1.20 m/s, 5 paired perturbations.
- q_b: 256, 513, 1,281, 2,563, 5,000 N/m.
- Angles: −5°, −3°, −2°, −1°, 0°, +1°, +2°, +3°, +5°.
- Bale mass: 340, 408 and 590 kg (dry 750 lb, typical 900 lb, wet 1,300 lb straw bale). 5 × 9 × 3 × 5 = 675 runs.
- For each run also report lift behavior: tine sag relative to the bale during the 3 s hold (cm), drop, and whether the lift check passes.

Targets (qualitative, to be confirmed with operators):
1. 0° passes.
2. ±1° to ±2° pass.
3. ±5° fails (bale pushed).
4. Lift holds a 590 kg bale with sag of a few cm at most.

**STOP.** Write `report_v1_2_step2a.md`: tolerance vs. q_b, lift sag vs. q_b, and whether any single q_b meets all four targets.

## Step 2b — Only if no q_b meets all targets: add hardening
Make the per-direction cap grow with accumulated crushing (clearance) C:
`q_w(C) = q_w0 · (1 + C / C_h)` (or an exponential form, documented), with q_w0 low (early lateral yield) and C_h setting how fast the straw stiffens. Hardening off must reproduce v1.1 exactly (regression test). Keep the existing tests: force balance closes, plastic work ≥ 0.
Repeat the Step 2a sweep for 2–3 (q_w0, C_h) pairs.

**STOP.** Write `report_v1_2_step2b.md`.

## Step 3 — Check aligned results did not change
At the 5 boundary cells, 0°, 0.20 and 1.20 m/s, 5 paired perturbations: chosen parameters vs. v1.1. Aligned outcomes should match within noise.

**STOP.** Write `report_v1_2.md` with the recommended parameters and what field measurement would pin them down.

## Field measurements that would pin this down (for the user)
1. **Sideways push test:** insert a steel rod or one tine into a bale, push it sideways with a force gauge or luggage scale, record force vs. displacement over several cm. The early knee gives initial yield; the rising part gives hardening.
2. **Sag under load:** lift a bale on the spear and measure how far the tines sink into the bale (mark on the bale face).
3. **Ask operators:** how many degrees off can the spear be and still go in?
