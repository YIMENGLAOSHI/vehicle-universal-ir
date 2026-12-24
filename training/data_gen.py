#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""data_gen.py — 多底盘 × 天气 regime 的合成传感器数据（训练/验证）。

核心问题设定（「语义模型反哺纯算术内核」的动机）：
  车载 μ 估计器有系统性偏差——雨/雪/泥 regime 下，传感器给出的 mu_obs 偏高
  （湿滑被低估），纯算术内核用 mu_obs 会**高估减速能力** → 危险。
  语义修正器的任务：从（速度、mu_obs、温度、regime 特征）预测 mu_true。

诚实边界：全部合成、regime 参数手工设定，不代表真实物理；只用于让
「修正是否改善裁决」在管线层可检验。
"""
from __future__ import annotations

import random

SEED = 20261225
REGIMES = {
    "dry":   {"mu": (0.80, 0.05), "temp": (25, 6)},
    "wet":   {"mu": (0.50, 0.08), "temp": (18, 5)},
    "snow":  {"mu": (0.25, 0.06), "temp": (-3, 4)},
    "muddy": {"mu": (0.35, 0.07), "temp": (12, 5)},
}
# 各 regime 的观测偏差（正 = 观测偏高 = 危险方向）
OBS_BIAS = {"dry": 0.02, "wet": 0.12, "snow": 0.10, "muddy": 0.08}
OBS_NOISE = 0.05


def gen_wheeled(n=6000, seed=SEED):
    """返回 [(features: dict, mu_true, mu_obs)]。features 为纯数值。"""
    rng = random.Random(seed)
    out = []
    reg_names = list(REGIMES)
    for i in range(n):
        reg = reg_names[i % len(reg_names)]
        mu_true = max(0.05, min(1.5, rng.gauss(*REGIMES[reg]["mu"])))
        temp = max(-20.0, min(45.0, rng.gauss(*REGIMES[reg]["temp"])))
        speed = round(rng.uniform(5, 40), 2)
        mu_obs = max(0.05, min(1.5,
                     mu_true + OBS_BIAS[reg] + rng.gauss(0, OBS_NOISE)))
        out.append({
            "speed_mps": speed,
            "mu_obs": round(mu_obs, 4),
            "temp_c": round(temp, 2),
            "regime_dry": 1 if reg == "dry" else 0,
            "regime_wet": 1 if reg == "wet" else 0,
            "regime_snow": 1 if reg == "snow" else 0,
            "regime_muddy": 1 if reg == "muddy" else 0,
            "mu_true": round(mu_true, 4),
        })
    return out


if __name__ == "__main__":
    data = gen_wheeled(200)
    print("   样本 =", len(data))
    for reg in REGIMES:
        rows = [d for d in data if d["regime_" + reg] == 1]
        bias = sum(d["mu_obs"] - d["mu_true"] for d in rows) / len(rows)
        print("   %-6s 平均观测偏差 = %+.3f（正 = 危险方向）" % (reg, bias))
