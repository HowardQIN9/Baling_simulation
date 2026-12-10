# A1 v2 结果汇总（自动生成）

设计见 `results/exp_feedback_v1/A1_PLAN_V2.md`。每格 10 个配对样本：质量三角分布 340/408/590 kg，μ 在 0.25–0.80 均匀抽样，同一样本在各条件下相同。

## E1：插入阻力大小（80 次）

档位是 Mei 上限（0.2 m 处 1.24 kN/齿）的倍数。0°，动作 A。

| 档位 | 速度 (m/s) | 成功 | 失败原因 | 最终插入深度中位数 (m) |
| --- | --- | --- | --- | --- |
| 0.125 | 0.2 | 1/10 | safety_limit 6, push_limit 3 | 0.51 |
| 0.125 | 1.2 | 8/10 | safety_limit 2 | 0.65 |
| 0.25 | 0.2 | 0/10 | push_limit 10 | 0.45 |
| 0.25 | 1.2 | 0/10 | push_limit 7, safety_limit 3 | 0.46 |
| 0.5 | 0.2 | 0/10 | push_limit 10 | 0.31 |
| 0.5 | 1.2 | 0/10 | push_limit 10 | 0.29 |
| 1.0 | 0.2 | 0/10 | push_limit 10 | 0.31 |
| 1.0 | 1.2 | 0/10 | push_limit 10 | 0.23 |

E2 选用档位：**0.125**（1.20 m/s 下成功 ≥ 8/10 的最高档；都不到就取最低档）。

## E2：动作 × 速度 × 角度（300 次）

| 动作 | 速度 (m/s) | 角度 (°) | 成功 | 失败原因 | 最终插入深度中位数 (m) |
| --- | --- | --- | --- | --- | --- |
| A | 0.2 | -2 | 0/10 | push_limit 10 | 0.43 |
| A | 0.2 | -1 | 0/10 | push_limit 5, safety_limit 4, timeout 1 | 0.50 |
| A | 0.2 | 0 | 1/10 | safety_limit 6, push_limit 3 | 0.50 |
| A | 0.2 | 1 | 0/10 | safety_limit 5, push_limit 5 | 0.51 |
| A | 0.2 | 2 | 0/10 | safety_limit 5, push_limit 5 | 0.49 |
| A | 0.6 | -2 | 0/10 | push_limit 10 | 0.49 |
| A | 0.6 | -1 | 0/10 | push_limit 6, safety_limit 4 | 0.51 |
| A | 0.6 | 0 | 1/10 | safety_limit 6, push_limit 3 | 0.52 |
| A | 0.6 | 1 | 2/10 | push_limit 5, safety_limit 3 | 0.53 |
| A | 0.6 | 2 | 1/10 | push_limit 5, safety_limit 4 | 0.52 |
| A | 1.2 | -2 | 0/10 | push_limit 10 | 0.52 |
| A | 1.2 | -1 | 4/10 | push_limit 5, safety_limit 1 | 0.56 |
| A | 1.2 | 0 | 9/10 | safety_limit 1 | 0.65 |
| A | 1.2 | 1 | 6/10 | push_limit 2, safety_limit 2 | 0.65 |
| A | 1.2 | 2 | 4/10 | push_limit 4, safety_limit 2 | 0.57 |
| B | 0.2 | -2 | 0/10 | push_limit 6, safety_limit 4 | 0.48 |
| B | 0.2 | -1 | 0/10 | push_limit 6, safety_limit 4 | 0.49 |
| B | 0.2 | 0 | 0/10 | safety_limit 5, push_limit 5 | 0.48 |
| B | 0.2 | 1 | 0/10 | safety_limit 5, push_limit 5 | 0.47 |
| B | 0.2 | 2 | 0/10 | safety_limit 5, push_limit 5 | 0.46 |
| B | 0.6 | -2 | 0/10 | push_limit 6, safety_limit 4 | 0.50 |
| B | 0.6 | -1 | 0/10 | safety_limit 5, push_limit 4, timeout 1 | 0.51 |
| B | 0.6 | 0 | 0/10 | safety_limit 6, push_limit 4 | 0.49 |
| B | 0.6 | 1 | 0/10 | safety_limit 5, push_limit 5 | 0.48 |
| B | 0.6 | 2 | 0/10 | safety_limit 5, push_limit 5 | 0.47 |
| B | 1.2 | -2 | 0/10 | push_limit 6, safety_limit 4 | 0.50 |
| B | 1.2 | -1 | 4/10 | safety_limit 3, push_limit 2, timeout 1 | 0.59 |
| B | 1.2 | 0 | 9/10 | safety_limit 1 | 0.66 |
| B | 1.2 | 1 | 6/10 | safety_limit 2, push_limit 2 | 0.66 |
| B | 1.2 | 2 | 4/10 | safety_limit 4, push_limit 2 | 0.56 |

### E2 按样本的 μ 和质量分组（全部条件合计）

| μ | 质量 | 成功 |
| --- | --- | --- |
| μ<0.45 | >446 kg | 8/90 |
| μ<0.45 | ≤446 kg | 10/90 |
| μ≥0.45 | >446 kg | 8/30 |
| μ≥0.45 | ≤446 kg | 25/90 |
