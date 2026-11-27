"""Generate the pre-grid resistance-based prediction lines."""
from pathlib import Path
import csv

import numpy as np
import yaml

from analyze import read, series
from analyze_force import resistance
from batch import RESULTS


def main(output: Path = RESULTS):
    config = yaml.safe_load((output / "config.yaml").read_text())
    model = config["model"]
    weight = model["bale"]["mass"] * 9.8
    mu_ins = model["friction"]["bale_spear"]
    b = read(output / "timeseries" / "p05_center_B.csv")
    split = max(i for i, row in enumerate(b) if row["state"] == "neutral")
    before = [row for row in b[:split] if row["state"] == "insert"]
    after = [row for row in b[split + 1:] if row["state"] == "insert"]
    delta_ground, delta_wall = (
        np.median(series(after, field)) - np.median(series(before, field))
        for field in ("fn_ground_truth_n", "wall_normal_n")
    )
    delta_friction = mu_ins * delta_wall
    with (output / "figures" / "prediction_lines.csv").open("w", newline="") as stream:
        writer = csv.writer(stream, lineterminator="\n")
        writer.writerow(["f_cut_per_tine_n", "cutting_all_tines_n", "tine_friction_n",
                         "total_r_n", "weight_n", "delta_ground_n", "delta_wall_n",
                         "added_tine_friction_n", "mu_a_boundary", "mu_b_boundary",
                         "mu_above_which_press_improves_margin"])
        for cut in config["grid"]["f_cut_per_tine"]:
            _, cutting, friction = resistance(output, f"p05_resistance_{cut}")
            c, f = cutting.mean(), friction.mean()
            total = c + f
            writer.writerow([cut, *[f"{value:.9f}" for value in (
                c, f, total, weight, delta_ground, delta_wall, delta_friction,
                total / weight, (total + delta_friction) / (weight + delta_ground),
                delta_friction / delta_ground
            )]])


if __name__ == "__main__":
    main()
