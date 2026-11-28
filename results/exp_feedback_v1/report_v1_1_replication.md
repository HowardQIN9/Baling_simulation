# Model v1.1 replication

This replication tests the opt-in cutting law at **v0 = 5 mm/s**, using the velocity branch at **ab2b289**. The original comparison uses the main plug-in at **74e8cee**. All trials use center A, μ_g = 0.25, 165 N/tine, nominal 0° and the original 0.20 m/s controller profile. The two arms share the same inputs. The exact group repeats the original zero-perturbation run five times at seed 16525. The other group uses the five Phase 1 perturbations and their original seeds. Twenty new runs completed.

Force jumps use the Phase 1 detector, with a threshold above 200 N over 1–5 ms during driving insertion. Sliding cutting force is the mean across 1 ms samples with bale speed above 0.03 m/s and positive shaft overlap. The group mean shown is the arithmetic mean of the five per-run sliding force means. Success includes the lift and 3 s hold.

| Inputs | Model | Pickup success | Insertion force jumps | Mean sliding cutting (N) |
| --- | --- | ---: | ---: | ---: |
| Exact pilot, repeated seed | Original | 0/5 | 2,964 | 628.9 |
| Exact pilot, repeated seed | v1.1 tanh | 2/5 | 0 | 615.4 |
| Phase 1 paired perturbations | Original | 0/5 | 3,267 | 608.4 |
| Phase 1 paired perturbations | v1.1 tanh | 1/5 | 0 | 597.5 |

The two group means decreased by **2.16%** and **1.80%**, within the 5% target. Nine of ten individual pairs stayed within 5%. One exact-pilot comparison was **5.56% lower**, so the force bound does not hold pair by pair. Chatter suppression reproduced across all ten v1.1 runs. The original pilot's pickup success reproduced twice in five exact repeats and once across the five distinct perturbations. The samples do not establish a reliable pickup-rate improvement. The cutting option remains opt-in.

The [run table](v1_1_replication/runs.csv) records each setting and revision. [Per-run force metrics](v1_1_replication/force_metrics.csv) and [compressed 1 ms traces](v1_1_replication/force_traces/) are included.
