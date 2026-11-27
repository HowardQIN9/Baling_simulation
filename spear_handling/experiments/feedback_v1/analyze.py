"""Generate Phase 0 figures and summarize run and force measurements."""
import csv
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from batch import RESULTS


def read(path):
    with path.open(newline="") as stream:
        return list(csv.DictReader(stream))


def series(rows, key):
    return np.array([float(row[key]) for row in rows])


def main(output=RESULTS):
    rows = sorted(read(output / "runs.csv"), key=lambda row: row["run_id"])
    traces = {row["run_id"]: read(output / "timeseries" / (row["run_id"] + ".csv"))
              for row in rows}
    figures = output / "figures"
    figures.mkdir(exist_ok=True)
    center_b = traces.get("p0_center_B_matched") or traces["p0_center_B"]
    figure, axes = plt.subplots(2, 2, figsize=(9, 6), layout="constrained", sharex=True)
    for label in ("A", "B"):
        trace = traces["p0_center_A"] if label == "A" else center_b
        t = series(trace, "time_s")
        for ax, key, ylabel in zip(axes.flat,
                                    ["depth_m", "bale_displacement_m", "vehicle_advance_m", "fn_ground_truth_n"],
                                    ["Relative depth (m)", "Bale displacement (m)", "Vehicle advance (m)", "Downward load (N)"]):
            ax.plot(t, series(trace, key), label=label)
            ax.set_ylabel(ylabel)
            ax.grid(alpha=.25)
        axes[1, 1].plot(t, series(trace, "fn_cylinder_n"), linestyle="--", alpha=.6,
                        label=f"{label} cylinder estimate")
    for ax in axes[1, :]:
        ax.set_xlabel("Time from first contact (s)")
    axes[0, 0].axhline(.10, color="grey", linestyle=":", linewidth=1)
    axes[0, 0].axhline(.60, color="grey", linestyle=":", linewidth=1)
    axes[0, 0].legend()
    axes[1, 1].legend(fontsize=8)
    figure.savefig(figures / "phase0_center.png", dpi=150)
    plt.close(figure)

    figure, ax = plt.subplots(figsize=(7, 4), layout="constrained")
    for row in (item for item in rows if item["run_id"].startswith("p0_resistance")):
        trace = [sample for sample in traces[row["run_id"]] if sample["state"] == "insert"]
        depth = series(trace, "depth_m")
        force = -series(trace, "axial_force_on_spear_n")
        cut = row["f_cut_per_tine"]
        ax.plot(depth, force, label=f"{cut} N/tine")
        increasing = np.r_[True, depth[1:] > np.maximum.accumulate(depth)[:-1]] if len(depth) else []
        if len(depth) and depth[0] <= .10 and depth.max() >= .60:
            samples = np.linspace(.10, .60, 501)
            mean = np.interp(samples, depth[increasing], force[increasing]).mean()
            print(f"{cut} N/tine: historical wall-normal mean = {mean:.1f} N (depth weighted)")
        else:
            print(f"{cut} N/tine: incomplete 0.10–0.60 m coverage")
    ax.set(xlabel="Relative depth (m)", ylabel="Historical compressive wall-normal load (N)")
    ax.axvspan(.10, .60, color="grey", alpha=.12)
    ax.grid(alpha=.25)
    ax.legend()
    figure.savefig(figures / "phase0_resistance.png", dpi=150)
    plt.close(figure)

    trace = [sample for sample in center_b if sample["state"] in ("brake_shallow", "press", "neutral")]
    if trace:
        truth, estimate = (series(trace, key) for key in ("fn_ground_truth_n", "fn_cylinder_n"))
        print(f"B brake/press/settle tracking: bias {(estimate-truth).mean():.1f} N, "
              f"RMSE {np.sqrt(np.mean((estimate-truth)**2)):.1f} N")
        if np.std(truth) and np.std(estimate):
            print(f"B Pearson r = {np.corrcoef(truth, estimate)[0, 1]:.3f}")
    for row in rows:
        trace = traces[row["run_id"]]
        t = series(trace, "time_s")
        gaps = int(np.count_nonzero(np.diff(t) > .0205))
        print(row["run_id"], row["outcome"], "depth", row["final_depth_m"], "push",
              row["max_bale_disp_m"], "press", row["press_increment_n"],
              "samples", len(t), "gaps", gaps)


if __name__ == "__main__":
    main()
