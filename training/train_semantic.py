#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""train_semantic.py — 训练语义修正器并蒸馏为有界修正表（JSON 工件）。

流程：
  1. data_gen 生成合成数据（dry/wet/snow/muddy，μ 观测带系统性偏差）；
  2. scikit-learn GradientBoostingRegressor 学 mu_true = f(features)；
  3. **蒸馏**：把模型预测按 (regime × 速度档) 桶聚合为中位修正值，
     导出纯 JSON 查找表 —— 引擎侧 kernel/semantic_bridge.py 是**纯 stdlib**，
     只吃这张表，不依赖 sklearn（与 bioir「引擎零依赖/训练分离」同例）；
  4. 报告：模型在留出集上的 MAE，以及蒸馏表对模型的逼近误差（最大绝对差）；
  5. 工件带自身 sha256，semantic_bridge 加载时校验完整性。

诚实边界：合成数据、手工 regime 参数；蒸馏表只在表内 regime×速度档有效，
越界输入按保守回退（不修正）处理。
"""
from __future__ import annotations

import hashlib
import json
import os
import sys

import numpy as np
from sklearn.ensemble import GradientBoostingRegressor
from sklearn.metrics import mean_absolute_error
from sklearn.model_selection import train_test_split

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from data_gen import gen_wheeled, REGIMES  # noqa: E402

FEATURES = ["speed_mps", "mu_obs", "temp_c",
            "regime_dry", "regime_wet", "regime_snow", "regime_muddy"]
SPEED_BUCKETS = [(0, 12), (12, 22), (22, 32), (32, 45)]


def bucket(speed):
    for i, (lo, hi) in enumerate(SPEED_BUCKETS):
        if lo <= speed < hi:
            return i
    return len(SPEED_BUCKETS) - 1


def main():
    data = gen_wheeled(6000)
    X = np.array([[d[f] for f in FEATURES] for d in data])
    y = np.array([d["mu_true"] for d in data])
    Xtr, Xte, ytr, yte, dtr, dte = train_test_split(
        X, y, data, test_size=0.25, random_state=42)

    model = GradientBoostingRegressor(n_estimators=200, max_depth=3,
                                      random_state=42)
    model.fit(Xtr, ytr)
    pred = model.predict(Xte)
    mae_model = mean_absolute_error(yte, pred)
    mae_obs = mean_absolute_error([d["mu_obs"] for d in dte], yte)
    print("   模型留出集 MAE      = %.4f" % mae_model)
    print("   观测 μ 的基线 MAE  = %.4f" % mae_obs)
    print("   修正方向改善       = %.4f（正 = 语义模型赢）" % (mae_obs - mae_model))

    # ---- 蒸馏为 (regime × 速度档) 查找表 ----
    table = {}
    reg_keys = [("regime_dry", "dry"), ("regime_wet", "wet"),
                ("regime_snow", "snow"), ("regime_muddy", "muddy")]
    max_dev = 0.0
    for key, reg in reg_keys:
        for bi, (lo, hi) in enumerate(SPEED_BUCKETS):
            idx = [i for i, d in enumerate(dte)
                   if d[key] == 1 and lo <= d["speed_mps"] < hi]
            if not idx:
                continue
            # 修正值 = 中位(模型预测 − mu_obs)：引擎侧 mu_used = mu_obs + corr
            corr = float(np.median(pred[idx] - np.array(
                [d["mu_obs"] for d in dte])[idx]))
            table["%s|b%d" % (reg, bi)] = round(corr, 4)
            # 蒸馏表与模型在桶内的一致性
            dev = float(np.max(np.abs(
                corr - (pred[idx] - np.array([d["mu_obs"] for d in dte])[idx]))))
            max_dev = max(max_dev, dev)
    print("   蒸馏表桶数 =", len(table), " 蒸馏最大偏差 = %.4f" % max_dev)

    artifact = {
        "artifact": "vehicle-universal-ir/semantic-mu-correction",
        "version": "0.1.0",
        "trained_with": "scikit-learn GradientBoostingRegressor(n=200, depth=3)",
        "data": "synthetic multi-regime wheeled (n=6000, seed 20261225), FIXTURE_ONLY",
        "features": FEATURES,
        "speed_buckets": SPEED_BUCKETS,
        "table": table,
        "bounds": {
            "correction_abs_max": 0.25,
            "note": "修正幅度硬钳制 ±0.25；引擎侧另受 PHYS1 (a_max ≤ μ·g) 上限",
        },
        "metrics": {"model_mae": round(mae_model, 4),
                    "obs_baseline_mae": round(mae_obs, 4),
                    "distill_max_deviation": round(max_dev, 4)},
        "deployment": "kernel/semantic_bridge.py 纯 stdlib 消费本表；模型本身不进引擎",
    }
    blob = json.dumps(artifact, ensure_ascii=False, indent=1, sort_keys=True)
    artifact["self_sha256"] = hashlib.sha256(blob.encode("utf-8")).hexdigest()
    out = os.path.join(HERE, "artifacts", "semantic_mu_table.json")
    os.makedirs(os.path.dirname(out), exist_ok=True)
    blob = json.dumps(artifact, ensure_ascii=False, indent=1, sort_keys=True)
    open(out, "w", encoding="utf-8", newline="\n").write(blob + "\n")
    print("   工件写出", out, "（self_sha256 在案）")


if __name__ == "__main__":
    main()
