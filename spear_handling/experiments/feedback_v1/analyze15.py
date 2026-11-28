"""Summarize paired Phase 1.5 screens, retaining historical Phase 1 baselines."""
import csv
import json
import math
from collections import Counter

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import yaml

from analyze import read, series
from batch import RESULTS, phase15, phase15_settings
from spikes import jumps, paired_trace


def key(row):
    return (float(row["mu_g"]), int(row["f_cut_per_tine"]),
            float(row["max_speed_cmd"]), int(row["entry_angle_cmd_deg"]))


def trace_metrics(trace):
    insertion = [row for row in trace if row["state"] in ("insert", "brake_lift")]
    if not insertion:
        return dict(depth=math.nan, entry_speed=math.nan, entry_angle=math.nan,
                    ground=math.nan, wall=math.nan, friction=math.nan)
    speed = (float(trace[0]["actual_speed_m_s"]) if "actual_speed_m_s" in trace[0] else
             (float(trace[1]["vehicle_advance_m"]) - float(trace[0]["vehicle_advance_m"])) /
             (float(trace[1]["time_s"]) - float(trace[0]["time_s"])))
    engaged = [row for row in trace if row["state"] == "insert" and .05 <= float(row["depth_m"]) <= .30]
    return dict(depth=max(series(insertion, "depth_m")), entry_speed=speed,
                entry_angle=float(trace[0]["spear_angle_deg"]),
                **{target: float(np.median(series(engaged, source))) if engaged else math.nan
                   for target, source in (("ground", "fn_ground_truth_n"), ("wall", "wall_normal_n"),
                                          ("friction", "tine_friction_n"))})


def heatmap(output, sweep, points, cells):
    samples = {(r["mu_g"], r["cut_n_per_tine"], r["cap_m_s"], r["angle_deg"]): r
               for r in cells if r["sweep"] == sweep}
    if sweep == "center":
        xs = sorted({a for _, _, _, a in points})
        ys = sorted({v for _, _, v, _ in points})
        mu, cut, _, _ = points[0]
        lookup = lambda x, y: (mu, cut, y, x)
        ylabels = [f"{v:.2f}" for v in ys]
        xlabel, ylabel = "Nominal tip angle (°)", "Speed cap (m/s)"
    else:
        xs = sorted({p[2 if sweep == "speed" else 3] for p in points})
        ys = list(dict.fromkeys((mu, cut) for mu, cut, _, _ in points))
        lookup = (lambda x, y: (*y, x, 0)) if sweep == "speed" else (lambda x, y: (*y, .20, x))
        ylabels = [f"{mu:.2f} / {cut}" for mu, cut in ys]
        xlabel = "Speed cap (m/s)" if sweep == "speed" else "Nominal tip angle (°)"
        ylabel = "Ground μ / cutting N per tine"
    values = [[samples[lookup(x,y)]["successes"] for x in xs] for y in ys]
    fig, ax = plt.subplots(figsize=(7.5, 4.6), layout="constrained")
    image = ax.imshow(values, vmin=0, vmax=5, cmap="YlGn")
    for i, y in enumerate(ys):
        for j, x in enumerate(xs):
            row = samples[lookup(x,y)]
            ax.text(j, i, f"{row['successes']}/5" + ("*" if row["sim_errors"] else ""),
                    ha="center", va="center", color="white" if row["successes"] == 5 else "black")
    ax.set(xticks=list(range(len(xs))), xticklabels=xs, yticks=list(range(len(ys))),
           yticklabels=ylabels, xlabel=xlabel, ylabel=ylabel)
    ax.set_title("Complete insertion and lift success (* contains a sim error)")
    fig.colorbar(image, ax=ax, label="Successes")
    name = "speed_angle" if sweep == "center" else sweep
    fig.savefig(output / "figures" / f"phase1_5_{name}.png", dpi=150)
    plt.close(fig)


def forces(output, settings, grouped, traces, replay):
    fig, axes = plt.subplots(3, 2, figsize=(11, 8.4), layout="constrained")
    chosen = {}
    for idx, (sweep, points) in enumerate(settings.items()):
        runs = [r for point in points for r in grouped[point]
                if r["phase"] == "1.5" and traces[r["run_id"]]]
        successes = [r for r in runs if r["outcome"] == "success"]
        failures = [r for r in runs if r["outcome"] not in ("sim_error", "success")]
        if not successes and replay and replay["outcome"] == "success" and key(replay) in points:
            successes.append(replay)
        pairs = [(a,b) for a in successes for b in failures]
        if pairs:
            good, bad = min(pairs, key=lambda pair: (
                key(pair[0])[:2] != key(pair[1])[:2], pair[0]["seed"] != pair[1]["seed"],
                abs(key(pair[0])[2] - key(pair[1])[2]), abs(key(pair[0])[3] - key(pair[1])[3]),
                pair[0]["run_id"], pair[1]["run_id"],
            ))
        else:
            good, bad = (successes or [None])[0], (failures or [None])[0]
        chosen[sweep] = []
        for ax, label, row in zip(axes[idx], ("success", "failure"), (good, bad)):
            if row is None:
                ax.set_title(f"{sweep} · no eligible {label}")
                continue
            chosen[sweep].append((row["run_id"], row["outcome"], row["max_depth_m"],
                                  row["max_bale_disp_m"]))
            trace = traces[row["run_id"]]
            t = series(trace, "time_s")
            for k,l in (("cutting_n", "Cutting"), ("tine_friction_n", "Tine friction"),
                        ("ground_normal_n", "Ground normal"), ("ground_fx_n", "Ground X")):
                ax.plot(t, series(trace,k), label=l, linewidth=.9)
            speed = ax.twinx()
            speed.plot(t, series(trace,"bale_speed_m_s"), "--", color="#4d254a", linewidth=1.1,
                       label="Bale speed")
            mu,cut,v,a=key(row)
            ax.set(title=f"{sweep} · {label} | μ {mu:.2f}, {cut} N, {v:.2f} m/s, {a:+d}°",
                   xlabel="Time from contact (s)", ylabel="Force (N)")
            speed.set_ylabel("Bale X speed (m/s)")
            ax.grid(alpha=.2)
    h,l = axes[0,0].get_legend_handles_labels()
    if h:
        from matplotlib.lines import Line2D
        h.append(Line2D([],[],color="#4d254a", linestyle="--"))
        l.append("Bale speed")
        axes[0,0].legend(h,l,loc="upper right",fontsize=7,ncol=2)
    fig.savefig(output/"figures"/"phase1_5_forces.png",dpi=140)
    plt.close(fig)
    return chosen


def load_rmse(traces, rows):
    fields = ("fn_ground_truth_n", "fn_cylinder_n", "fn_two_cylinder_n",
              "fx_two_cylinder_n", "material_fx_n", "material_fz_n")
    valid = np.array([[float(x[k]) for k in fields] for r in rows
        for x in traces[r["run_id"]] if x["state"]=="insert"])
    valid = valid[np.isfinite(valid).all(axis=1)]
    truth, lift, two, axial, real_axial, fz = valid.T
    def stats(estimate, observed):
        error=estimate-observed
        return [float(error.mean()),float(np.sqrt(np.mean(error**2)))]
    return {"samples":len(valid), "lift_vs_ground":stats(lift,truth),
            "two_vs_ground":stats(two,truth), "two_axial_vs_material":stats(axial,real_axial),
            "lift_vs_material_down":stats(lift,-fz), "two_vs_material_down":stats(two,-fz)}


def cutting_pilot(output):
    baseline, controller, clock = paired_trace(output, "A")
    run_id = "p15_cutting_hysteresis"
    folder = output / "force_traces" / run_id
    metadata = json.loads((folder / "result.json").read_text())
    pilot = np.genfromtxt(folder / "force_steps.csv.gz", delimiter=",", names=True)
    rows = read(output / "timeseries" / (run_id + ".csv"))
    pilot_clock = metadata["contact_time_sim_s"] + series(rows, "time_s")
    summary = {}
    for name, steps, trace, control_times in (
        ("baseline", baseline, controller, clock), ("pilot", pilot, rows, pilot_clock)
    ):
        t = steps["time_s"]
        index = np.clip(np.searchsorted(control_times, t, side="right") - 1, 0, len(trace) - 1)
        insert = ((control_times[0] <= t) & (t <= control_times[-1]) &
                  (np.asarray([r["state"] for r in trace])[index] == "insert"))
        slid = insert & (steps["bale_vx_m_s"] > .03) & (steps["overlap_m"] > 0.)
        samples = np.flatnonzero(insert)
        windows = np.split(samples, np.flatnonzero(np.diff(samples) > 1) + 1)
        cutting = steps["cutting_n"]
        summary[name] = dict(
            insertion_samples=int(insert.sum()), sliding_samples=int(slid.sum()),
            sliding_duty=float((cutting[slid] > 0.).mean()),
            insertion_duty=float((cutting[insert] > 0.).mean()),
            mean_cutting_n=float(cutting[insert].mean()),
            jumps=sum(len(jumps(steps["axial_n"][window])) for window in windows),
        )
    return summary


def main(output=RESULTS):
    config = yaml.safe_load((output/"config.yaml").read_text())
    settings = phase15_settings(config)
    rows = read(output/"runs.csv")
    fresh = [r for r in rows if r["phase"]=="1.5" and r["run_id"].startswith("p15_mu")]
    if {r["run_id"] for r in fresh} != {r["run_id"] for r in phase15(config,"")}:
        raise ValueError(f"Incomplete Phase 1.5 grid: {len(fresh)} new rows")
    points=set(p for group in settings.values() for p in group)
    baseline=[r for r in rows if r["phase"]=="1" and r["policy"]=="A" and key(r) in points]
    used=fresh+baseline
    grouped={p:[r for r in used if key(r)==p] for p in points}
    assert all(len(group)==5 for group in grouped.values())
    traces={r["run_id"]:read(output/"timeseries"/(r["run_id"]+".csv")) for r in used}
    metrics={ident:trace_metrics(trace) for ident,trace in traces.items()}
    f=output/"figures"
    table=[]
    for pred in read(f/"phase1_5_predictions.csv"):
        point=(float(pred["mu_g"]),int(pred["cut_n_per_tine"]),float(pred["cap_m_s"]),int(pred["angle_deg"]))
        group=grouped[point]
        measure=[metrics[r["run_id"]] for r in group]
        table.append(dict(sweep=pred["sweep"], mu_g=point[0],cut_n_per_tine=point[1],
            cap_m_s=point[2],angle_deg=point[3],predict_depth=pred["predict_reach_depth"],
            observed_depth_060=sum(m["depth"]>=.60 for m in measure),
            observed_depth_059=sum(m["depth"]>=.59 for m in measure),
            successes=sum(r["outcome"]=="success" for r in group),
            sim_errors=sum(r["outcome"]=="sim_error" for r in group),
            entry_speed_median=float(np.nanmedian([m["entry_speed"] for m in measure])),
            entry_angle_median=float(np.nanmedian([m["entry_angle"] for m in measure])),
            early_ground_net_median=float(np.nanmedian([m["ground"] for m in measure])),
            early_wall_normal_median=float(np.nanmedian([m["wall"] for m in measure])),
            early_tine_friction_median=float(np.nanmedian([m["friction"] for m in measure]))))
    with (f/"phase1_5_observed_vs_predicted.csv").open("w",newline="") as stream:
        w=csv.DictWriter(stream,fieldnames=tuple(table[0]),lineterminator="\n")
        w.writeheader()
        w.writerows(table)
    for sweep,group in settings.items():
        heatmap(output,sweep,group,table)
    replay = next((r for r in rows if r["run_id"].startswith("p15_angle_force_replay")
                   and r["outcome"] == "success"), None)
    if replay:
        traces[replay["run_id"]] = read(output/"timeseries"/(replay["run_id"]+".csv"))
    chosen=forces(output,settings,grouped,traces,replay)
    historical=[r for r in rows if r["phase"]=="1"]
    b_split=Counter(("not observed" if not r["pressed"] else r["pressed"],r["outcome"])
                    for r in historical if r["policy"]=="B")
    summary=dict(runs=len(fresh),baselines=len(baseline), outcomes=dict(Counter(r["outcome"] for r in fresh)),
                 startup={p:dict(Counter(r["startup_retries"] for r in group))
                          for p,group in (("phase1",historical),("phase15",fresh))},
                 refreshed=dict(Counter(r["readiness_refreshes"] for r in fresh)),
                 b_split={f"{a}/{b}":n for (a,b),n in b_split.items()},
                 rmse=load_rmse(traces,fresh), selected=chosen, pilot=cutting_pilot(output),
                 errors=[(r["run_id"],r["reason"]) for r in fresh if r["outcome"]=="sim_error"])
    print(json.dumps(summary,indent=2))


if __name__=="__main__":
    main()
