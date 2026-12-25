#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""rail.py — 铁路重载：轮轨粘着 + 制动波传播（文献锚定的**机理模型**）。

口径（必须先读，否则会被误用）：
  * 本文件的粘着曲线取 Polach 切向力模型的函数形式——它是轮轨接触领域的通行做法
    （参见 Zirek & Voltr 等，《Railway Engineering Science》2020，doi:10.1007/s40534-020-00223-w，
    该文用滚轮试验台标定了 dry / water / greasy 三种表面条件的参数组）。
    这里的参数是**该文献形式下的设定值**，不是本仓实测，也不是线路数据。
  * 因此本模块的用途是**机理与流程验证**：验证"μ 观测偏乐观 → 蒸馏表修正 →
    物理钳制兜底"这条闭环在铁路形态上是否成立、是否比基线好、负向对照是否失效。
    **不得**据此声称已在真实铁路上验证。真实数据接入见 docs/INDUSTRY-SELECTION.md §5。
  * 文献同时给出量级佐证：干态粘着利用率常 <0.3，湿态可达 1.0
    （doi:10.1177/09544097261467449）——即"按设计干态 μ 裁决"确实系统性乐观。

制动波：列车管减压波沿车列传播（典型量级 100–300 m/s，需核实），
列尾车辆达到全制动的时刻晚于本务，故**有效反应时间 = 司机反应 + 传播延迟**。
"""
from __future__ import annotations

import json
import os

G = 9.81

# Polach 形式参数：f = |f0 * ((1-A)·e^(-B·|w|) + A)|，w 为 creepage
# 三档表面条件。数值为文献形式下的设定值（**非实测**），用于机理闭环。
POLACH = {
    "dry":        {"f0": 0.33, "A": 0.15, "B": 0.22},
    "wet":        {"f0": 0.18, "A": 0.20, "B": 0.35},
    "contaminated": {"f0": 0.09, "A": 0.30, "B": 0.55},
}

# 制动波传播速度（m/s）——典型量级，**进入该行业前须用规范/线路数据替换**
WAVE_SPEED_MPS = 150.0

# 文献参数集（docs/INDUSTRY-SELECTION.md §5 取数结果，出处逐项见 JSON）：
# 装载后 WAVE_SPEED 变为文献值（272 m/s，120 型阀紧急制动波速，两来源交叉），
# 并提供《列车牵引计算规程》口径的速度相关粘着公式 standard_mu()。
PARAMS_PATH = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                           "data", "rail_line_params.json")


def load_params(path=None):
    """读取文献参数集。失败不静默——按参数跑就必须带上出处。"""
    p = path or PARAMS_PATH
    with open(p, encoding="utf-8") as fh:
        return json.load(fh)


def standard_mu(v_kmh, surface):
    """《列车牵引计算规程》口径粘着系数（速度相关）：
    dry = 0.0624 + 45.60/(260+v)；wet = 0.0405 + 13.55/(120+v)。

    与 polach_mu 的分工：polach 是"机理形式"（含 creepage），本公式是
    "牵引计算口径"（不含 creepage）。--params 模式下基线换用本公式，
    对应"工程上真正拿来算制动距离的那套数"。出处见 rail_line_params.json。
    只支持 dry/wet——规程口径没有 contaminated 档，不发明。
    """
    if surface not in ("dry", "wet"):
        raise KeyError("标准口径只有 dry/wet（%r 不在）——污染态须实测，不猜" % surface)
    v = float(v_kmh)
    if v < 0:
        raise ValueError("STDM1 速度不得为负")
    mu = (0.0624 + 45.60 / (260.0 + v)) if surface == "dry" \
        else (0.0405 + 13.55 / (120.0 + v))
    return round(mu, 5)

RAIL_FREIGHT = {
    "profile_id": "urn:vehicle-ir:profile:rail-freight-10k",
    "chassis_type": "ground_wheel",
    "mass_kg": 10000 * 1000,               # 万吨级列车总重（档案按整列等效）
    "max_speed_mps": 27.8,                 # 100 km/h
    # 粘着限制下的可用减速远小于制动缸能力：0.15 g 量级，由 μ 钳制得出
    "max_decel_mps2": 1.6,
    "reaction_time_s": 1.5,                # 司机+控制链路（不含波传播，见 brake_wave_delay_s）
    "actuators": {"fields": ["brake_pct", "sand_pct", "reverse_thrust_pct"],
                  "envelope": {"brake_pct": {"min": 0, "max": 100},
                               "sand_pct": {"min": 0, "max": 100},
                               "reverse_thrust_pct": {"min": 0, "max": 100}}},
    "sim_only": True,
}


def polach_mu(regime, creepage):
    """Polach 形式的系数粘着（CoA）。regime 必须在 POLACH 内，否则报错——不猜。"""
    if regime not in POLACH:
        raise KeyError("未知表面条件 %r（可选 %s）" % (regime, sorted(POLACH)))
    p = POLACH[regime]
    w = abs(float(creepage))
    f = p["f0"] * ((1.0 - p["A"]) * pow(2.718281828459045, -p["B"] * w) + p["A"])
    return round(abs(f), 5)


def achievable_decel(regime, creepage=0.02):
    """给定表面条件与滑移量下的可达减速 (m/s²) = μ·g。"""
    return round(polach_mu(regime, creepage) * G, 4)


def brake_wave_delay_s(train_length_m, wave_speed_mps=WAVE_SPEED_MPS):
    """列尾达到全制动相对本务的额外延迟（s）。

    这是"反应时间"在铁路形态下的真实构成——不是司机一个人的事。
    """
    L = float(train_length_m)
    if L < 0:
        raise ValueError("BRAKE1 列车长度不得为负")
    if wave_speed_mps <= 0:
        raise ValueError("BRAKE2 波速必须为正")
    return round(L / float(wave_speed_mps), 4)


def effective_reaction_s(train_length_m, driver_s=None, wave_speed_mps=WAVE_SPEED_MPS):
    """有效反应时间 = 本务反应 + 制动波传播到列尾的延迟。"""
    d = RAIL_FREIGHT["reaction_time_s"] if driver_s is None else float(driver_s)
    return round(d + brake_wave_delay_s(train_length_m, wave_speed_mps), 4)


def stopping_distance_m(speed_mps, a_max_mps2, reaction_s):
    """一维恒定减速 + 反应段：与 physics.compute_verdict 同一公式（不另立一套）。"""
    v = float(speed_mps)
    a = float(a_max_mps2)
    if a <= 0:
        raise ValueError("RAIL1 a_max 必须为正")
    return round(v * v / (2.0 * a) + v * float(reaction_s), 3)
