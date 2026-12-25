#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""train_rail_mu.py — 铁路 μ 乐观偏差的蒸馏修正环（纯标准库，可复算）。

数据性质（勿误读）：观测由 `kernel/rail.py` 的 **Polach 形式文献模型** + 人为注入的
"估计偏乐观"偏差生成，属**机理闭环验证**（FIXTURE_ONLY），不是线路实测。
本环要回答的问题只有一个：

    在铁路形态上，"按表面条件分桶的 μ 修正表"能否稳定优于
    (A) 不修正 与 (B) 全局单因子线性修正 —— 且增益在置换对照下消失？

判定线（与本仓 sim2real 同一套纪律）：
    1. 模型必须同时优于 A（不修正）与 B（全局单因子线性修正）；
    2. 危险侧误差（预测刹停距离 < 真值 5% 以上）比例必须下降；
    3. 两条对照各管一件事：**打乱桶对应关系**（D）与**修正方向取反**（E）都必须变差；
    4. 留出集按**线路**切分（同线路不得同时出现在标定与验证），杜绝工况泄漏。

    注：第一版第 3 条写的是"打乱后增益必须消失（D ≥ A）"。跑出来发现该对照无效——
    本场景所有桶残差同号，随便打乱都还在向下修正，照样优于 A。
    它检验的是"有没有修正"而不是"分桶是否有效"。详见 train_rail_mu.py 内注释。
"""
from __future__ import annotations

import argparse
import hashlib
import json
import math
import os
import random
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, os.path.join(ROOT, "kernel"))

import rail                                    # noqa: E402
import semantic_bridge                         # noqa: E402

SEED = 20261225
SPEED_BUCKETS = [[0.0, 10.0], [10.0, 18.0], [18.0, 27.8]]
REGIMES = ["dry", "wet", "contaminated"]
# 注入的乐观偏差（乘性）：文献只支持"湿/污染态估计显著偏乐观"这一方向，
# 具体幅度是设定值 —— 换真实数据前不得当作已知常数引用。
OPTIMISM = {"dry": 1.06, "wet": 1.45, "contaminated": 1.90}
LINES = 12                    # 12 条线路，8 标定 / 4 留出
N_PER_LINE = 260
MISLABEL = 0.10               # 表面条件识别错误率


def gen(lit=None):
    """lit=None：Polach 形式基线（原 FIXTURE 模式）；
    lit=dict：文献模式（--params）——μ 基线换《列车牵引计算规程》口径的
    速度相关公式（dry/wet 两档，规程没有 contaminated，不发明），
    波速用文献值。注入偏差、闭环、判定全部不变——这就是 §5 的
    "换真参数、跑同一套判定"。"""
    rnd = random.Random(SEED)
    regimes = lit["regimes"] if lit else REGIMES
    rows = []
    for line in range(LINES):
        for _ in range(N_PER_LINE):
            reg_true = regimes[rnd.randrange(len(regimes))]
            v = round(rnd.uniform(4.0, 27.8), 2)
            creep = round(rnd.uniform(0.01, 0.06), 4)
            train_len = round(rnd.uniform(300.0, 1050.0), 1)
            if lit:
                mu_true = rail.standard_mu(v * 3.6, reg_true)
            else:
                mu_true = rail.polach_mu(reg_true, creep)
            # 车载估计：偏乐观 + 噪声
            mu_obs = mu_true * OPTIMISM[reg_true] + rnd.gauss(0.0, 0.012)
            mu_obs = round(max(0.03, min(0.60, mu_obs)), 4)
            # 识别出的表面条件有错误率
            if rnd.random() < MISLABEL:
                others = [x for x in regimes if x != reg_true]
                reg_obs = others[rnd.randrange(len(others))]
            else:
                reg_obs = reg_true
            a_true = min(rail.RAIL_FREIGHT["max_decel_mps2"], mu_true * rail.G)
            t_react = rail.effective_reaction_s(train_len, wave_speed_mps=lit["wave_mps"]) if lit \
                else rail.effective_reaction_s(train_len)
            stop_true = rail.stopping_distance_m(v, a_true, t_react)
            rows.append({"line": line, "regime_true": reg_true, "regime_obs": reg_obs,
                         "speed_mps": v, "creepage": creep, "train_len_m": train_len,
                         "mu_true": mu_true, "mu_obs": mu_obs,
                         "a_true": round(a_true, 4), "stop_true": stop_true})
    return rows


def fit_table(rows):
    """按 (识别到的表面条件, 速度桶) 取残差中位数；桥侧另有 ±0.25 钳制。"""
    buckets = {}
    for r in rows:
        bi = semantic_bridge._bucket(r["speed_mps"], SPEED_BUCKETS)
        buckets.setdefault("%s|b%d" % (r["regime_obs"], bi), []).append(
            r["mu_true"] - r["mu_obs"])
    table = {}
    for key, vals in sorted(buckets.items()):
        s = sorted(vals)
        med = s[len(s) // 2]
        table[key] = round(max(-semantic_bridge.CORRECTION_ABS_MAX,
                               min(semantic_bridge.CORRECTION_ABS_MAX, med)), 5)
    return table


def stop_pred(row, mu_used, wave_mps=None):
    a = min(rail.RAIL_FREIGHT["max_decel_mps2"], mu_used * rail.G)
    t = rail.effective_reaction_s(row["train_len_m"], wave_speed_mps=wave_mps) \
        if wave_mps else rail.effective_reaction_s(row["train_len_m"])
    return rail.stopping_distance_m(row["speed_mps"], a, t)


def evaluate(rows, mu_of, wave_mps=None):
    errs, danger = [], 0
    for r in rows:
        p = stop_pred(r, mu_of(r), wave_mps)
        errs.append(abs(p - r["stop_true"]))
        if p < r["stop_true"] * 0.95:          # 低估刹停距离 >5% = 危险侧
            danger += 1
    n = len(rows)
    mae = sum(errs) / n
    return {"n": n, "mae_m": round(mae, 4),
            "danger_rate": round(danger / n, 4),
            "p95_m": round(sorted(errs)[int(0.95 * n) - 1], 4)}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--check", action="store_true",
                    help="复算并与已提交工件比对（CI 用；比对 --params 对应的 _lit 工件）")
    ap.add_argument("--params", default=None,
                    help="文献参数集路径（如 kernel/data/rail_line_params.json）："
                         "μ 基线换《列车牵引计算规程》口径公式、波速换文献值，"
                         "闭环与判定原样重跑（§5 的取数落地）")
    a = ap.parse_args()

    lit = None
    wave = None
    suffix = ""
    if a.params:
        prm = rail.load_params(a.params)
        wave = float(prm["brake_wave_speed"]["value_used_mps"])
        lit = {"regimes": ["dry", "wet"], "wave_mps": wave}
        suffix = "_lit"

    rows = gen(lit)
    calib = [r for r in rows if r["line"] % 3 != 0]          # 8 条
    held = [r for r in rows if r["line"] % 3 == 0]           # 4 条，整线路留出
    table = fit_table(calib)
    if not table:
        raise SystemExit("蒸馏表为空：数据生成或分桶有问题")

    def mu_model(r):
        feats = {"speed_mps": r["speed_mps"], "regime": r["regime_obs"]}
        art = {"table": table, "speed_buckets": SPEED_BUCKETS,
               "bounds": {"correction_abs_max": semantic_bridge.CORRECTION_ABS_MAX}}
        mu, info = semantic_bridge.correct_mu(r["mu_obs"], feats, art)
        return mu

    ratio = sorted((r["mu_true"] / r["mu_obs"]) for r in calib)
    k_lin = ratio[len(ratio) // 2]

    arms = {
        "A_no_correction": evaluate(held, lambda r: r["mu_obs"], wave),
        "B_linear_factor": evaluate(held, lambda r: r["mu_obs"] * k_lin, wave),
        "C_binned_table": evaluate(held, mu_model, wave),
    }

    # 置换对照：把表键打乱（修正值贴到错误的表面条件上）
    rnd = random.Random(SEED + 1)
    keys = sorted(table)
    vals = [table[k] for k in keys]
    rnd.shuffle(vals)
    shuffled = dict(zip(keys, vals))

    def mu_perm(r):
        feats = {"speed_mps": r["speed_mps"], "regime": r["regime_obs"]}
        art = {"table": shuffled, "speed_buckets": SPEED_BUCKETS,
               "bounds": {"correction_abs_max": semantic_bridge.CORRECTION_ABS_MAX}}
        mu, _ = semantic_bridge.correct_mu(r["mu_obs"], feats, art)
        return mu

    arms["D_permuted_control"] = evaluate(held, mu_perm, wave)

    # 反向对照：把学到的修正**取反**贴上（方向错就一定更差，否则方向不可信）
    def mu_signflip(r):
        feats = {"speed_mps": r["speed_mps"], "regime": r["regime_obs"]}
        art = {"table": {k: -v for k, v in table.items()},
               "speed_buckets": SPEED_BUCKETS,
               "bounds": {"correction_abs_max": semantic_bridge.CORRECTION_ABS_MAX}}
        mu, _ = semantic_bridge.correct_mu(r["mu_obs"], feats, art)
        return mu

    arms["E_signflip_control"] = evaluate(held, mu_signflip, wave)

    # 对照设计的更正（第一版留下的教训，写在这里不删）：
    #   原先要求「打乱表 D 不得优于 A」，但本场景所有桶残差**同号**（μ 一律被高估），
    #   任意打乱后仍是向下修正，照样优于 A —— 该对照检验的不是"分桶是否有效"，
    #   而是"有没有向下修正"，属于无效对照。改为两条各管一件事的对照：
    #     · D vs C：桶与表面条件的**对应关系**有没有价值（打乱后应变差）
    #     · E vs A：学到的**方向**有没有价值（取反后应变差）
    ok = []
    ok.append(("优于 A（不修正）",
               arms["C_binned_table"]["mae_m"] < arms["A_no_correction"]["mae_m"]))
    ok.append(("优于 B（全局线性因子 k=%.3f）" % k_lin,
               arms["C_binned_table"]["mae_m"] < arms["B_linear_factor"]["mae_m"]))
    ok.append(("危险侧误差下降（≤A）",
               arms["C_binned_table"]["danger_rate"] <= arms["A_no_correction"]["danger_rate"]))
    ok.append(("分桶对应有价值（C 优于打乱表 D）",
               arms["C_binned_table"]["mae_m"] < arms["D_permuted_control"]["mae_m"]))
    ok.append(("修正方向可信（C 优于取反表 E，且 E 劣于 A）",
               arms["C_binned_table"]["mae_m"] < arms["E_signflip_control"]["mae_m"]
               and arms["E_signflip_control"]["mae_m"] > arms["A_no_correction"]["mae_m"]))

    if lit:
        data_note = ("LITERATURE_CITED: μ 基线=《列车牵引计算规程》口径速度公式(dry/wet)、"
                     "制动波速=%.0f m/s（120 型阀，两来源交叉），均为已引文献值而非线路实测；"
                     "再叠加注入的乐观偏差。n=%d (seed %d)，%d 条线路按线路留出 4 条。"
                     % (wave, len(rows), SEED, LINES))
    else:
        data_note = ("POLACH-form literature-anchored simulator + injected optimism bias; "
                     "n=%d (seed %d) over %d lines, 4 held out by line. "
                     "FIXTURE_ONLY — 非线路实测，不得引用为真实验证。"
                     % (len(rows), SEED, LINES))

    art = {
        "artifact": "vehicle-universal-ir/rail-mu-correction" + suffix,
        "bounds": {"correction_abs_max": semantic_bridge.CORRECTION_ABS_MAX,
                   "note": "修正幅度硬钳制 ±0.25；引擎侧另受 a_max ≤ μ·g 上限"},
        "data": data_note,
        "deployment": "kernel/semantic_bridge.py 消费本表；模型不进引擎",
        "features": ["speed_mps", "mu_obs", "regime_dry", "regime_wet",
                     "regime_contaminated", "train_len_m"],
        "model": {"kind": "binned-median residual table",
                  "bins": len(table), "linear_factor": round(k_lin, 5)},
        "metrics": {"held_out_lines": [i for i in range(LINES) if i % 3 == 0],
                    "arms": arms},
        "speed_buckets": SPEED_BUCKETS,
        "table": table,
    }
    body = json.dumps({k: v for k, v in art.items() if k != "self_sha256"},
                      ensure_ascii=False, indent=1, sort_keys=True)
    art["self_sha256"] = hashlib.sha256(body.encode("utf-8")).hexdigest()

    out_dir = os.path.join(HERE, "artifacts")
    os.makedirs(out_dir, exist_ok=True)
    tp = os.path.join(out_dir, "rail_mu_table%s.json" % suffix)
    ep = os.path.join(out_dir, "rail_eval%s.json" % suffix)

    if a.check:
        old = json.load(open(tp, encoding="utf-8"))
        same_sha = old.get("self_sha256") == art["self_sha256"]
        same_metrics = old.get("metrics") == art["metrics"]
        print("   工件哈希一致 = %s ｜ 指标可复算一致 = %s" % (same_sha, same_metrics))
        return 0 if (same_sha and same_metrics) else 1

    json.dump(art, open(tp, "w", encoding="utf-8"), ensure_ascii=False, indent=1)
    open(tp, "a", encoding="utf-8").write("\n")
    json.dump({"seed": SEED, "arms": arms, "gates": ok, "linear_factor": round(k_lin, 5)},
              open(ep, "w", encoding="utf-8"), ensure_ascii=False, indent=1)
    open(ep, "a", encoding="utf-8").write("\n")

    print("   标定 %d 条 ｜ 留出 %d 条（按线路切分，留出线路 %s）" % (
        len(calib), len(held), [i for i in range(LINES) if i % 3 == 0]))
    print("   蒸馏表 %d 桶；全局线性因子 k = %.4f" % (len(table), k_lin))
    for name in ("A_no_correction", "B_linear_factor", "C_binned_table",
                 "D_permuted_control", "E_signflip_control"):
        m = arms[name]
        print("   %-18s MAE=%7.2f m  危险侧=%.1f%%  p95=%8.2f m" % (
            name, m["mae_m"], m["danger_rate"] * 100, m["p95_m"]))
    print()
    allok = True
    for label, passed in ok:
        allok = allok and passed
        print("   [%s] %s" % ("OK  " if passed else "FAIL", label))
    print("\n   工件 = training/artifacts/rail_mu_table%s.json  sha=%s"
          % (suffix, art["self_sha256"][:16]))
    return 0 if allok else 1


if __name__ == "__main__":
    sys.exit(main())
