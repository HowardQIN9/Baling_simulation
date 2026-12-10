"""A1 v2: choose the E2 resistance level from E1, and summarize both experiments."""
import argparse
from collections import Counter, defaultdict
import csv
from pathlib import Path
import re

import yaml

ID = re.compile(r"a1(e[12])_L([\d.]+)_(\w)_v([\d.]+)_a([+-]\d+)_k(\d+)")


def load(output):
    rows = []
    for row in csv.DictReader((output / "runs.csv").open()):
        match = ID.fullmatch(row["run_id"])
        if match:
            exp, level, policy, speed, angle, k = match.groups()
            rows.append(dict(row, exp=exp, level=float(level), pol=policy,
                             speed=float(speed), angle=int(angle), k=int(k)))
    return rows


def choose(output):
    config = yaml.safe_load((output / "config.yaml").read_text())["a1"]
    passed = Counter(r["level"] for r in load(output)
                     if r["exp"] == "e1" and r["speed"] == config["e1_pass_speed"]
                     and r["outcome"] == "success")
    ok = [lv for lv in config["levels"] if passed[lv] >= config["e1_pass_count"]]
    return max(ok) if ok else min(config["levels"])


def table(rows, key, columns):
    groups = defaultdict(list)
    for r in rows:
        groups[key(r)].append(r)
    lines = ["| " + " | ".join(columns) + " | 成功 | 失败原因 | 最终插入深度中位数 (m) |",
             "|" + " --- |" * (len(columns) + 3)]
    for name in sorted(groups):
        group = groups[name]
        win = sum(r["outcome"] == "success" for r in group)
        fails = Counter(r["outcome"] for r in group if r["outcome"] != "success")
        depths = sorted(float(r["final_depth_m"]) for r in group if r["final_depth_m"])
        median = f"{depths[len(depths) // 2]:.2f}" if depths else "—"
        reasons = ", ".join(f"{k} {v}" for k, v in fails.most_common()) or "—"
        lines.append("| " + " | ".join(str(x) for x in name) +
                     f" | {win}/{len(group)} | {reasons} | {median} |")
    return "\n".join(lines)


def summarize(output):
    rows = load(output)
    e1 = [r for r in rows if r["exp"] == "e1"]
    e2 = [r for r in rows if r["exp"] == "e2"]
    text = ["# A1 v2 结果汇总（自动生成）", "",
            "设计见 `results/exp_feedback_v1/A1_PLAN_V2.md`。每格 10 个配对样本：质量三角分布 340/408/590 kg，"
            "μ 在 0.25–0.80 均匀抽样，同一样本在各条件下相同。", "",
            f"## E1：插入阻力大小（{len(e1)} 次）", "",
            "档位是 Mei 上限（0.2 m 处 1.24 kN/齿）的倍数。0°，动作 A。", "",
            table(e1, lambda r: (r["level"], r["speed"]), ["档位", "速度 (m/s)"]), "",
            f"E2 选用档位：**{choose(output)}**（1.20 m/s 下成功 ≥ 8/10 的最高档；都不到就取最低档）。", ""]
    if e2:
        text += [f"## E2：动作 × 速度 × 角度（{len(e2)} 次）", "",
                 table(e2, lambda r: (r["pol"], r["speed"], r["angle"]),
                       ["动作", "速度 (m/s)", "角度 (°)"]), ""]
        heavy = defaultdict(lambda: [0, 0])
        for r in e2:
            mass = float(r["bale_mass"]); mu = float(r["mu_g"])
            key = ("μ<0.45" if mu < .45 else "μ≥0.45", "≤446 kg" if mass <= 446 else ">446 kg")
            heavy[key][0] += r["outcome"] == "success"; heavy[key][1] += 1
        text += ["### E2 按样本的 μ 和质量分组（全部条件合计）", "", "| μ | 质量 | 成功 |", "| --- | --- | --- |"]
        text += [f"| {a} | {b} | {s}/{n} |" for (a, b), (s, n) in sorted(heavy.items())]
    (output / "summary.md").write_text("\n".join(text) + "\n")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("--choose", action="store_true")
    args = parser.parse_args()
    if args.choose:
        print(choose(args.output))
    else:
        summarize(args.output)
