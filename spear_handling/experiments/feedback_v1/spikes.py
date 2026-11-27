"""Analyze the existing center-point 1 ms traces without starting Gazebo."""
from collections import Counter
import csv
import gzip

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from analyze import read, series
from batch import RESULTS


def paired_trace(output, policy):
    run_id = f"p05_center_{policy}"
    steps = np.genfromtxt(output / "force_traces" / run_id / "force_steps.csv.gz",
                          delimiter=",", names=True)
    rows = read(output / "timeseries" / (run_id + ".csv"))
    # Match the first 50 Hz record by the exact corrected axial force.
    start = np.flatnonzero(np.isclose(steps["axial_n"], -float(rows[0]["axial_force_on_spear_n"]),
                                      rtol=0, atol=1e-8))
    if len(start) != 1:
        raise ValueError(f"Cannot uniquely align {run_id} controller and physics logs")
    control_times = steps["time_s"][start[0]] + series(rows, "time_s")
    return steps, rows, control_times


def jumps(force, level=200., horizon=5):
    events = []
    reset = 0
    for end in range(1, len(force)):
        start = max(reset, end - horizon)
        if end == start:
            continue
        begin = start + np.argmax(abs(force[end] - force[start:end]))
        if abs(force[end] - force[begin]) > level:
            events.append((begin, end))
            reset = end
    return events


def study(output=RESULTS):
    figures = output / "figures"
    figure, axes = plt.subplots(4, 2, figsize=(11, 8), sharex="col", layout="constrained")
    out = []
    summary = []
    for col, policy in enumerate(("A", "B")):
        s, rows, ct = paired_trace(output, policy)
        time, axial, cut, v, overlap = (s[key] for key in
                                       ("time_s", "axial_n", "cutting_n", "bale_vx_m_s", "overlap_m"))
        assert np.allclose(np.diff(time), .001)
        mode = np.array([r["state"] for r in rows])
        valves = np.column_stack([series(rows, key) for key in ("lift_valve", "tilt_valve")])
        states = ct[1:][mode[1:] != mode[:-1]]
        changes = ct[1:][np.any(valves[1:] != valves[:-1], axis=1)]
        on = cut > 1e-6
        contact = overlap > 1e-8
        contact_file = output / "force_traces" / f"p05_center_{policy}" / "contact_points.csv.gz"
        with gzip.open(contact_file, "rt", newline="") as stream:
            rigid_times = {float(row["time_s"]) for row in csv.DictReader(stream)}
        rigid = np.isin(time, sorted(rigid_times))
        # Require the first contact ramp to have passed for switches used in the mechanism check.
        off_idx = np.flatnonzero(on[:-1] & ~on[1:]) + 1
        on_idx = np.flatnonzero(~on[:-1] & on[1:]) + 1
        events = jumps(axial)
        groups = Counter()
        for lo, hi in events:
            tag = []
            for label, indices in (("cut_on", on_idx), ("cut_off", off_idx)):
                if np.any((indices > lo) & (indices <= hi)):
                    tag.append(label)
            if any(np.any(signal[lo:hi] != signal[lo + 1:hi + 1])
                   for signal in (contact, rigid)):
                tag.append("contact_edge")
            if np.any(on[lo:hi + 1]) and np.all(on[lo:hi + 1]) and np.ptp(cut[lo:hi + 1]) > 100:
                tag.append("cut_amplitude")
            # Controller commands are sampled at 50 Hz. These are associations within one sample.
            for label, marks in (("controller_mode", states), ("valve_change", changes)):
                if np.any((marks >= time[lo] - .020) & (marks <= time[hi] + .020)):
                    tag.append(label)
            if not tag:
                tag = ["other"]
            groups.update(tag)
            out.append(dict(policy=policy, start_sim_s=time[lo], end_sim_s=time[hi],
                            axial_span_n=np.ptp(axial[lo:hi + 1]), signals="|".join(tag)))
        # Show the transition into sustained forward bale motion for A and B.
        moving = off_idx[(v[off_idx] > .03) & contact[off_idx]][0]
        start = time[moving] - .50
        window = (time >= start) & (time <= start + 2.)
        first = np.flatnonzero(window)[0]
        depth = np.interp(time[window], ct, series(rows, "depth_m"))
        world_tip = s["bale_x_m"][window] + depth
        signals = [(cut[window], "Cutting (N)"), ((axial-cut)[window], "Tine friction (N)"),
                   (v[window], "Bale X speed (m/s)"), (depth - depth[0], "Tip advance (m)")]
        for ax, (value, ylabel) in zip(axes[:, col], signals):
            ax.plot(time[window] - time[first], value, linewidth=1)
            ax.set_ylabel(ylabel)
            ax.grid(alpha=.25)
        axes[3, col].plot(time[window] - time[first], world_tip - world_tip[0], label="World X proxy")
        axes[3, col].lines[0].set_label("Bale-relative depth")
        axes[3, col].legend(fontsize=8)
        axes[0, col].set_title(f"Center {policy} · first cutting interruption while sliding")
        zoom = axes[0, col].inset_axes([.63, .16, .32, .53])
        edge = time[moving]
        burst = (time >= edge - .005) & (time <= edge + .020)
        zoom.step(1e3 * (time[burst] - edge), cut[burst], where="post", linewidth=1)
        zoom.set(xlabel="ms from first interruption", yticks=[0, 660])
        zoom.tick_params(labelsize=7)
        zoom.xaxis.label.set_size(7)
        axes[3, col].set_xlabel("Window time (s)")
        slipping = (ct[-1] >= time) & (time >= ct[0]) & contact & (v > .03)
        print(policy, "jump events", len(events), dict(groups))
        print(policy, "slide cut on fraction", float(on[slipping].mean()),
              "off/on edges while sliding", sum(slipping[off_idx]), sum(slipping[on_idx]))
        for label, ix in (("off", off_idx), ("on", on_idx)):
            i = ix[slipping[ix]]
            print(policy, label, "sliding speeds", np.percentile(v[i], [0, 50, 100]) if len(i) else [])
        print(policy, "longest cutting-off slide streak (ms)",
              max((len(k) for k in np.split(np.flatnonzero(slipping & ~on),
                   np.flatnonzero(np.diff(np.flatnonzero(slipping & ~on)) > 1) + 1)), default=0))
        summary.append((policy, len(events), dict(groups)))
    with (figures / "phase1_spike_events.csv").open("w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=tuple(out[0]), lineterminator="\n")
        writer.writeheader()
        writer.writerows(out)
    figure.savefig(figures / "phase1_spikes.png", dpi=150)
    return summary


if __name__ == "__main__":
    study()
