"""Check the Phase 0.5 force balance and plot the measured force components."""
import csv
import gzip

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from batch import RESULTS
from analyze import read, series


def force_balance(output, run_id, mass):
    directory = output / "force_traces" / run_id
    steps = np.genfromtxt(directory / "force_steps.csv.gz", delimiter=",", names=True)
    time = steps["time_s"]
    native = {kind: np.zeros((len(time), 3)) for kind in ("ground", "shaft", "other")}
    bodies = set()
    with gzip.open(directory / "contact_points.csv.gz", "rt", newline="") as stream:
        for row in csv.DictReader(stream):
            index = np.searchsorted(time, float(row["time_s"]))
            assert index < len(time) and time[index] == float(row["time_s"])
            bale_is_first = row["bale_is_1"] == "1"
            side = 1 if bale_is_first else 2
            bodies.add(row["collision_2" if bale_is_first else "collision_1"])
            native[row["kind"]][index] += [float(row[f"body{side}_f{axis}_n"]) for axis in "xyz"]
    velocity = steps["bale_vx_m_s"]
    ma = mass * np.diff(velocity, prepend=velocity[0]) / np.diff(time, prepend=time[0] - .001)
    ground = native["ground"]
    material_x = steps["material_fx_n"]
    contact_x = sum(force[:, 0] for force in native.values())
    total = material_x + contact_x
    active = steps["overlap_m"] > 0.
    slide = active & (velocity > .03) & (ground[:, 2] > 500.)
    residual = total - ma
    ratio = np.hypot(ground[slide, 0], ground[slide, 1]) / ground[slide, 2]
    print(run_id, "native counterparts:", sorted(bodies))
    for label, mask in (("embedded", active), ("sliding", slide)):
        quantiles = [5, 50, 95]
        print(label, "duration", mask.sum() * .001, "closure RMSE",
              np.sqrt(np.mean(residual[mask] ** 2)), "closure max", abs(residual[mask]).max())
        print("median material X, ground X, ground Z, mass times acceleration",
              np.median(np.column_stack((material_x, ground[:, 0], ground[:, 2], ma))[mask], axis=0))
        print("material X p05/p50/p95", np.percentile(material_x[mask], quantiles))
    print("sliding effective mu min/median/max", ratio.min(), np.median(ratio), ratio.max())
    print("sliding signed Fx/Fz median", np.median(ground[slide, 0] / ground[slide, 2]))
    print("max rigid axial magnitudes", {k: abs(v[:, 0]).max() for k, v in native.items()})
    first = np.flatnonzero(active)[0]
    first_move = np.flatnonzero(slide)[0]
    print("first slide after contact", time[first_move] - time[first])
    return time[first:] - time[first], material_x[first:], ground[first:, 0], total[first:], ma[first:]


def resistance(output, run_id):
    rows = [row for row in read(output / "timeseries" / (run_id + ".csv"))
            if row["state"] == "insert"]
    depths = series(rows, "depth_m")
    mask = np.r_[True, depths[1:] > np.maximum.accumulate(depths)[:-1]]
    target = np.linspace(.10, .60, 501)
    if depths[0] > target[0] or depths[mask][-1] < target[-1]:
        raise ValueError(f"{run_id} lacks full resistance interval")
    terms = [np.interp(target, depths[mask], series(rows, key)[mask])
             for key in ("cutting_n", "tine_friction_n", "wall_normal_n")]
    print(run_id, "cut, friction, total, wall normal, nonzero cutting samples",
          terms[0].mean(), terms[1].mean(), (terms[0] + terms[1]).mean(), terms[2].mean(),
          np.count_nonzero(terms[0]))
    return target, terms[0], terms[1]


def action_b(output, config):
    all_rows = read(output / "timeseries" / "p05_center_B.csv")
    stopped_press = max(i for i, row in enumerate(all_rows) if row["state"] == "neutral")
    continuing = [row for row in all_rows[stopped_press + 1:] if row["state"] == "insert"]
    peak = min(continuing, key=lambda row: float(row["axial_force_on_spear_n"]))
    for label, rows in (("before", [row for row in all_rows[:stopped_press] if row["state"] == "insert"]),
                        ("after", continuing)):
        friction, normal, overlap, down = (series(rows, key) for key in
            ("tine_friction_n", "wall_normal_n", "shaft_overlap_m", "fn_ground_truth_n"))
        bound = config["friction"]["bale_spear"] * (normal + config["interaction"]["confinement_per_m"] * overlap)
        print(label, "medians friction, normal, downward, friction/(normal+confinement), fraction of cap",
              np.median(friction), np.median(normal), np.median(down),
              np.median(friction / np.maximum(1e-9, normal + config["interaction"]["confinement_per_m"] * overlap)),
              np.median(friction / np.maximum(1e-9, bound)))
    print("corrected B peak", peak)
    return all_rows


def main(output=RESULTS):
    import yaml
    config = yaml.safe_load((output / "config.yaml").read_text())
    figures = output / "figures"
    time, material, ground, total, ma = force_balance(output, "p05_center_A",
                                                      config["model"]["bale"]["mass"])
    rows_b = action_b(output, config["model"])
    figure, axes = plt.subplots(3, 1, figsize=(9, 8), layout="constrained")
    axes[0].plot(time, material, label="Embedded shafts")
    axes[0].plot(time, ground, label="Ground")
    axes[0].plot(time, total, label="Net force", alpha=.7)
    axes[0].plot(time, ma, "--", label="Mass × acceleration", alpha=.75)
    axes[0].set(title="A · horizontal force on bale", ylabel="Force (N)")
    for label, key in (("Cutting", "cutting_n"), ("Tine friction", "tine_friction_n"),
                       ("Ground normal minus weight", "fn_ground_truth_n")):
        axes[1].plot(series(rows_b, "time_s"), series(rows_b, key), label=label)
    axes[1].set(title="B · cutting, friction and downward load", ylabel="Force (N)")
    for cut in config["phase0"]["resistance_cutting_per_tine_n"]:
        depth, cutting, friction = resistance(output, f"p05_resistance_{cut}")
        axes[2].plot(depth, cutting + friction, label=f"{cut} N/tine")
    axes[2].set(title="High-friction trials · corrected axial resistance",
                xlabel="Relative depth (m)", ylabel="Force (N)")
    for axis in axes[:2]:
        axis.set_xlabel("Time from first contact (s)")
    for axis in axes:
        axis.grid(alpha=.25)
        axis.legend(loc="best", fontsize=8)
    figure.savefig(figures / "phase0_5_forces.png", dpi=150)


if __name__ == "__main__":
    main()
