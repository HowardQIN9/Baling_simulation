# Model v1.2 · Step 1 · Current lateral contact law

The existing model has permanent local crushing and a bearing cap. **Neither activated in the +3°, 1.20 m/s diagnostic.** The four tines still accumulated **2.53 kN** of compressive wall-normal load and **1.08 kN** of axial tine friction at the wall-load peak. The bale reached the push limit at **0.406 m** insertion. The code and the segment data explain why an elastic wall response below the existing cap can already push the bale.

The v1.1 cutting replication was completed first. The two mean sliding cutting-force changes were −2.16% and −1.80%. Nine of ten pairs stayed within 5%, and all ten v1.1 runs had zero detected jumps. [v1.1 replication report](report_v1_1_replication.md)

## 1. Passage geometry and lateral offset

All positions in this calculation are in the bale frame. Let **o**, **a** be the current shaft root and unit axis, and **o₀**, **a₀** the root and axis at the first valid overlap. The model lays 32 slabs across the bale's projection along **a₀**. Each slab remains fixed in that entry coordinate. For slab center cᵢ and width Δ, intersect the finite shaft's bale overlap with the shaft parameters s that satisfy the following inequality.

$$
c_i-\Delta/2 \le (\mathbf{o}-\mathbf{o}_0)\cdot\mathbf{a}_0+s(\mathbf{a}\cdot\mathbf{a}_0)
\le c_i+\Delta/2
$$

Call the resulting covered interval [lᵢ, uᵢ] and its length dsᵢ = uᵢ − lᵢ. The perpendicular case assigns the whole covered shaft interval to one half-open slab. On a slab's first engagement, set its anchor **pᵢ** at the midpoint of the covered interval. Subsequent calls sample the shaft at the closest covered point to that anchor.

$$
\begin{aligned}
\mathbf{p}_i &\leftarrow \mathbf{o}+\tfrac12(l_i+u_i)\mathbf{a} &&\text{on first engagement only} \\
s_i &= \operatorname{clip}\big((\mathbf{p}_i-\mathbf{o})\cdot\mathbf{a},l_i,u_i\big) \\
\mathbf{e}_i &= (I-\mathbf{a}\mathbf{a}^{T})(\mathbf{o}+s_i\mathbf{a}-\mathbf{p}_i)
\end{aligned}
$$

The anchor is fixed once made. Different slabs can have anchors on different parts of the actual shaft path, because they activate at different times. The resulting sampled passage is therefore a history of initial shaft coverage. The current shaft direction transports the 16 wall normals by rotating the original transverse basis from **a₀** to **a**, without tracking shaft spin. That rotation leaves the stored anchors in place. [EmbeddedSpear.hh](../../spear_handling/src/EmbeddedSpear.hh) · [Material model documentation](../../docs/spear_material_model.md)

## 2. Wall load and the existing cap

Let **nⱼ** denote a transported wall normal, Cᵢⱼ its stored nonnegative clearance, dᵢⱼ = **eᵢ** · **nⱼ** the projected offset and vᵢⱼ the relative velocity projected onto **nⱼ**. With 16 directions, the quadrature weight is α = 4/16. The model computes a per-direction limit q_w from the configured resultant bearing limit q_b.

$$
q_w=\frac{q_b\sin(\pi/16)}{\alpha}
$$

The code updates clearance using displacement, then calculates compression and the spring–damper line load. Each wall contributes a force Nᵢⱼ proportional to actual covered length.

$$
\begin{aligned}
C_{ij}^{+} &= \max(C_{ij},0,d_{ij}-q_w/k_t) \\
h_{ij} &= d_{ij}-C_{ij}^{+} \\
N_{ij} &=
\begin{cases}
0 & h_{ij}<0 \\
\alpha\,ds_i\,\operatorname{clip}(k_t h_{ij}+c_t v_{ij},0,q_w) & h_{ij}\ge 0
\end{cases} \\
\mathbf{F}_{\mathrm{bearing},i} &=\sum_j N_{ij}\mathbf{n}_j,\quad
N_i=\sum_j N_{ij}
\end{aligned}
$$

Here k_t = 200,000 N/m², c_t = 4,200 N·s/m² and q_b = 5,000 N/m. Thus q_w = **3,901.8 N/m** before quadrature and the static clearance-growth threshold is q_w/k_t = **19.51 mm** for a wall with zero clearance. Velocity can activate the force clamp independently of the displacement-based clearance update. The configured q_b bounds the **resultant bearing vector per metre of covered shaft**. Axial friction uses the scalar sum Nᵢ. Opposing or oblique wall forces can contribute to that sum even when their vector projections partly cancel.

## 3. What remains after unloading

Each wall's clearance can grow and cannot shrink while its passage history is retained. That is permanent local widening, stored independently for each direction. Unloading relaxes the elastic spring and opens a gap if displacement falls below the new clearance. The anchor and slab reference axis stay fixed, and the code stores no translated plastic centerline. When a shaft loses all overlap, its state resets, so the enlarged passage is lost after full withdrawal.

## 4. Wall load and tine friction

Let ξᵢ be the stored axial bristle displacement, vₐ the relative axial speed, kₐ and cₐ the axial stiffness and damping, and c₀ the confinement load per metre. The model uses the sign of the trial force to select the insertion (0.40) or withdrawal (0.30) coefficient. The axial force Dᵢ is then capped using the **scalar** wall-normal load.

$$
\begin{aligned}
T_i &= [k_a(\xi_i+v_a\Delta t)+c_a v_a]ds_i \\
D_i &= \operatorname{clip}\big(T_i,-\mu(N_i+c_0 ds_i),+\mu(N_i+c_0 ds_i)\big)
\end{aligned}
$$

When the force clips, the code updates ξᵢ to be consistent with Dᵢ, so bristle yielding also exists in the axial direction. The cutting term is separate and uses the v1.1 tanh option with v₀ = 5 mm/s in this diagnostic.

## 5. Center A measurement at +3° and 1.20 m/s

One headless run used μ_g = 0.25, 165 N/tine, 300 kg, the extended profile, seed 16525 and zero perturbations. The measured contact entry was **+2.90° at 1.20 m/s**. A temporary build from branch base `be46e3f` wrote diagnostic values at the 1 ms physics step. It logged the existing equations' intermediate values without changing the force law. The checked-in material and contact source files match the v1.1 implementation at `ab2b289`. The summed segment loads and covered lengths matched the independently logged aggregate channels within 10⁻⁸ N and 10⁻⁸ m.

[Per-segment offset, wall-normal load and cap activity](figures/v1_2_step1_lateral_segments.png)

| Peak wall-load snapshot | Measurement |
| --- | ---: |
| Time after first recorded contact | 0.533 s |
| Insertion depth at nearest preceding 50 Hz sample | 0.404 m |
| Covered length summed across four tines | 1.622 m |
| Active segments | 44, 11 per tine |
| Maximum offset from the fixed anchor | 13.78 mm |
| Sum of compressive wall loads | 2,531 N, about 633 N per tine |
| Largest per-wall trial line load before quadrature | 2,762 N/m |
| Segments at the upper cap | 0/44 |
| Axial tine friction | 1,077 N |
| Virgin cutting | 660 N |

Across all **1,341 logged driving-insertion steps**, the upper cap was active at **zero** steps, and the clearance-growth test activated at **zero** steps. At the peak, the largest per-wall trial was about **71%** of its 3,902 N/m limit. This explains how substantial aggregate resistance develops without engaging the existing cap. Many sub-cap wall forces accumulate over 44 covered segments, and the axial friction calculation uses their scalar sum. At the peak, 0.40 × [2,531 N + (100 N/m × 1.622 m)] gives about **1,077 N**, matching the measured tine friction. The material model exerted about **1.84 kN** forward on the bale at that step. The 50 Hz sample immediately before it showed about **1.21 kN** of opposing ground force. The early failure in this run therefore occurred while the transverse response was still below the existing yield threshold.

[Peak segment CSV](v1_2_step1/peak_segments.csv) · [Full 1 ms segment history](v1_2_step1/segments.csv.gz) · [Aggregate force trace](v1_2_step1/force_steps.csv.gz) · [Run inputs](v1_2_step1/trial.json) · [Run result](v1_2_step1/result.json)

Step 1 ends with the documented and measured existing model.
