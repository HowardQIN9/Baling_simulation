"""Generate the Phase 1 figures and report results from the completed grid."""
from collections import Counter
import json

import matplotlib
matplotlib.use("Agg")
import matplotlib.colors as colors
import matplotlib.pyplot as plt
import numpy as np
import yaml

from analyze import read, series
from batch import RESULTS, phase1


LABELS = ("both fail", "only A", "only B", "both succeed")
FAILURES = ("no_shallow", "stalled", "downforce_limit", "push_limit",
            "drop_after_lift", "timeout", "safety_limit", "tip_insert", "tip_lift",
            "align_fail", "sim_error")


def finish(fig, output, name):
    fig.savefig(output / "figures" / name, dpi=160)
    plt.close(fig)


def boundary(output, cuts, mus, counts, groups, shallow):
    prediction = read(output / "figures" / "prediction_lines.csv")
    fig, ax = plt.subplots(figsize=(8, 5.8), layout="constrained")
    cmap = colors.ListedColormap(["#dedfe4", "#8ebbea", "#efbe7f", "#8ac99b"])
    ax.pcolormesh(mus, cuts, groups, cmap=cmap, vmin=-.5, vmax=3.5, shading="nearest")
    for i, cut in enumerate(cuts):
        for j, mu in enumerate(mus):
            a, b = counts[i, j]
            mark = "\n× shallow" if shallow[i, j] else ""
            ax.text(mu, cut, f"A {a}/5 · B {b}/5{mark}", ha="center", va="center", fontsize=8)
    for key, label, style in (("mu_a_boundary", "A prediction", "-"),
                              ("mu_b_boundary", "B prediction", "--")):
        ax.plot(series(prediction, key), series(prediction, "f_cut_per_tine_n"), style,
                color="#282039", linewidth=1.5, label=label)
    ax.set(xticks=mus, yticks=cuts, xlim=(mus[0] - .025, max(mus[-1] + .025, .40)),
           xlabel="Ground friction coefficient", ylabel="Cutting force (N per tine)")
    from matplotlib.patches import Patch
    handles, _ = ax.get_legend_handles_labels()
    handles.extend(Patch(color=cmap(i), label=label) for i, label in enumerate(LABELS))
    ax.legend(handles=handles, loc="upper center", bbox_to_anchor=(.5, -0.11), ncol=3)
    finish(fig, output, "phase1_boundary.png")


def failures_plot(output, cuts, mus, cells):
    fig, axes = plt.subplots(2, 4, figsize=(13, 7), layout="constrained")
    for ax, code in zip(axes.flat, FAILURES):
        totals = np.array([[sum(r["outcome"] == code for r in cells[cut, mu])
                            for mu in mus] for cut in cuts])
        ax.imshow(totals, origin="lower", vmin=0, vmax=10, cmap="Oranges")
        for i, cut in enumerate(cuts):
            for j, mu in enumerate(mus):
                group = cells[cut, mu]
                a, b = [sum(r["outcome"] == code and r["policy"] == policy for r in group)
                        for policy in ("A", "B")]
                ax.text(j, i, f"{a}/{b}", ha="center", va="center", fontsize=8,
                        color="white" if a+b > 6 else "#212121")
        ax.set(title=code, xticks=range(len(mus)), xticklabels=[f"{mu:.2f}" for mu in mus],
               yticks=range(len(cuts)), yticklabels=cuts)
    fig.supxlabel("Ground friction coefficient")
    fig.supylabel("Cutting force (N per tine)")
    fig.suptitle("Failure count per cell · A/B")
    finish(fig, output, "phase1_failures.png")


def cost(output, cells, passing):
    metrics = (("time_to_success_s", "Time to success (s)"),
               ("max_bale_disp_m", "Peak bale displacement (m)"),
               ("peak_fn_ground_truth_n", "Peak downward load (N)"))
    fig, axes = plt.subplots(1, 3, figsize=(10, 4), layout="constrained")
    all_pairs = []
    summaries = []
    for cut, mu in passing:
        cell = cells[cut, mu]
        by_policy = {p: {r["seed"]: r for r in cell if r["policy"] == p
                         and r["outcome"] == "success"} for p in ("A", "B")}
        a, b = by_policy["A"], by_policy["B"]
        pairs = [(a[k], b[k]) for k in a.keys() & b.keys()]
        all_pairs.extend(pairs)
        summary = [f"{mu:.2f}", str(cut), str(len(pairs))]
        for key, _ in metrics:
            values = [(float(first[key]), float(second[key])) for first, second in pairs]
            summary.extend(f"{x:.3f}" for x in np.median(values, axis=0))
        summaries.append("| " + " | ".join(summary) + " |")
    for ax, (key, label) in zip(axes, metrics):
        if all_pairs:
            values = np.asarray([(float(a[key]), float(b[key])) for a, b in all_pairs])
            ax.scatter(values[:, 0], values[:, 1], s=24, alpha=.65)
            lo, hi = values.min(), values.max()
            ax.plot([lo, hi], [lo, hi], "--", color="grey", linewidth=1)
        else:
            ax.text(.5, .5, "No shared successful pairs", ha="center", va="center",
                    transform=ax.transAxes)
        ax.set(title=label, xlabel="A", ylabel="B")
        ax.grid(alpha=.2)
    finish(fig, output, "phase1_cost.png")
    return all_pairs, summaries


def tracking(output, runs):
    groups = {"press and settle": [], "driving insertion": [], "other states": []}
    for run in runs:
        path = output / "timeseries" / (run["run_id"] + ".csv")
        if run["policy"] != "B" or not path.exists():
            continue
        for row in read(path):
            if row["state"] in ("brake_shallow", "press", "neutral"):
                group = "press and settle"
            elif row["state"] == "insert":
                group = "driving insertion"
            else:
                group = "other states"
            pair = (float(row["fn_ground_truth_n"]), float(row["fn_cylinder_n"]))
            if all(np.isfinite(pair)):
                groups[group].append(pair)
    fig, axes = plt.subplots(1, 3, figsize=(11, 4), layout="constrained")
    summaries = []
    for (group, pairs), ax in zip(groups.items(), axes):
        if pairs:
            truth, estimate = np.asarray(pairs).T
            hb = ax.hexbin(truth, estimate, gridsize=42, bins="log", mincnt=1, cmap="viridis")
            lo, hi = min(truth.min(), estimate.min()), max(truth.max(), estimate.max())
            ax.plot([lo, hi], [lo, hi], "--", color="grey", linewidth=1)
            fig.colorbar(hb, ax=ax, label="Samples per bin")
            error = estimate - truth
            summaries.append(f"| {group} | {len(pairs):,} | {np.mean(error):.0f} | "
                             f"{np.sqrt(np.mean(error**2)):.0f} |")
        ax.set(title=group, xlabel="Ground reaction minus weight (N)", ylabel="Cylinder estimate (N)")
    finish(fig, output, "phase1_fn_tracking.png")
    return summaries


def main(output=RESULTS):
    config = yaml.safe_load((output / "config.yaml").read_text())
    grid = config["grid"]
    cuts, mus = grid["f_cut_per_tine"], grid["mu_g"]
    mapping = {r["run_id"]: r for r in read(output / "runs.csv") if r["phase"] == "1"}
    planned = list(phase1(config, ""))
    if set(mapping) != {r["run_id"] for r in planned}:
        raise ValueError(f"Expected {len(planned)} unique grid rows, got {len(mapping)}")
    for row in planned:
        observed = mapping[row["run_id"]]
        for key in ("mu_g", "f_cut_per_tine", "seed", "pert_height_m", "pert_angle_deg", "pert_lateral_m"):
            if float(observed[key]) != float(row[key]):
                raise ValueError(f"{row['run_id']} has mismatched {key}")
    runs = list(mapping.values())
    cells = {(cut, mu): [] for cut in cuts for mu in mus}
    for row in runs:
        cells[int(row["f_cut_per_tine"]), float(row["mu_g"])].append(row)
    shape = (len(cuts), len(mus))
    counts = np.zeros((*shape, 2), dtype=int)
    shallow = np.zeros(shape, dtype=bool)
    for i, cut in enumerate(cuts):
        for j, mu in enumerate(mus):
            cell = cells[cut, mu]
            counts[i, j] = [sum(r["outcome"] == "success" and r["policy"] == p for r in cell)
                            for p in ("A", "B")]
            shallow[i, j] = sum(r["outcome"] == "no_shallow" for r in cell) >= 3
    passed = counts >= grid["success_count_for_cell"]
    groups = passed[:, :, 0] + 2 * passed[:, :, 1]
    boundary(output, cuts, mus, counts, groups, shallow)
    failures_plot(output, cuts, mus, cells)
    pair_rows, cost_text = cost(output, cells, [(cut, mu) for i, cut in enumerate(cuts)
                                                for j, mu in enumerate(mus) if groups[i, j] == 3])
    fn_text = tracking(output, runs)
    prediction = read(output / "figures" / "prediction_lines.csv")
    expected = np.asarray(mus)[None, :, None] > np.column_stack(
        [series(prediction, "mu_a_boundary"), series(prediction, "mu_b_boundary")]
    )[:, None, :]
    region_count = Counter(groups.flat)
    pair_outcomes = Counter()
    for cell in cells.values():
        actions = {(r["seed"], r["policy"]): r["outcome"] for r in cell}
        for seed in {r["seed"] for r in cell}:
            first, second = (actions[seed, policy] for policy in ("A", "B"))
            if "sim_error" in (first, second):
                pair_outcomes["pair with sim_error"] += 1
            else:
                pair_outcomes[LABELS[int(first == "success") + 2 * int(second == "success")]] += 1
    predictions = {}
    for k, p in enumerate(("A", "B")):
        obs, pred = passed[:, :, k], expected[:, :, k]
        predictions[p] = dict(match=int((obs == pred).sum()),
                              predicted_only=int((pred & ~obs).sum()),
                              observed_only=int((obs & ~pred).sum()),
                              mismatches=[(mu, cut, bool(pred[i, j]), bool(obs[i, j]))
                                          for i, cut in enumerate(cuts) for j, mu in enumerate(mus)
                                          if pred[i, j] != obs[i, j]])
    summary = dict(
        commits=sorted({r["git_commit"] for r in runs}),
        categories={label: region_count[i] for i, label in enumerate(LABELS)},
        failures={p: dict(Counter(r["outcome"] for r in runs if r["policy"] == p)) for p in ("A", "B")},
        majority_no_shallow=int(shallow.sum()),
        paired_outcomes=dict(pair_outcomes),
        b_push_before_shallow=sum(r["policy"] == "B" and r["outcome"] == "push_limit"
                                  and r["reached_shallow"] == "False" for r in runs),
        paired_both_success=len(pair_rows), cost_text=cost_text, fn_text=fn_text,
        predictions=predictions,
        cells=[(mu, cut, int(counts[i, j, 0]), int(counts[i, j, 1]), LABELS[groups[i, j]])
               for i, cut in enumerate(cuts) for j, mu in enumerate(mus)],
        total_startup_retries=sum(int(r["startup_retries"] or 0) for r in runs),
        errors=[(r["run_id"], r["reason"], r["startup_timeout_notes"])
                for r in runs if r["outcome"] == "sim_error"],
    )
    print(json.dumps(summary, indent=2))


if __name__ == "__main__":
    main()
