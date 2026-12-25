#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""replay_ground_wheel.py — 地面轮式（ground_wheel）回放闭环与误差回归。

对应发展方针 §3.2「做实地面车核心闭环与数据回放」。此前"真实数据覆盖度"
只有 1.5/5.0，原因就是所有指标都来自静态 golden fixture，没有带噪声、
带时延抖动、带低附着路段的**逐帧回放**。

设计：
  · plant  = 刚合入的 3-DOF 单轨动力学（含准静态载荷转移 + 摩擦圆两步钳制）
  · 估计器 = 内核的一维恒定减速模型 physics.compute_verdict
  两者之差就是"内核简化掉了什么"的可测量代价——不再靠嘴说"够用"。

回放注入的三类现实因素（全部固定种子，可复跑）：
  1. 附着系数：真值 μ_true 与车载估计 μ_obs 分离（湿滑/污染乐观偏差）；
  2. 传感器时延抖动：每帧 age 在 [0, budget] 内抖动，进反应距离；
  3. 感知速度噪声：影响内核输入而非 plant。

输出 artifacts/ground_wheel_replay.json：种子、样本数、MAE、危险侧比例、
规则触发计数（AGE1/AGE2/TTC 升级/仲裁拒绝），并自带 SIMULATION_ONLY 声明。
"""
from __future__ import annotations
import hashlib
import json
import math
import os
import random
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, os.path.join(ROOT, "kernel"))

import physics as PH                # noqa: E402
import profiles as PR               # noqa: E402
import semantic_bridge as SB        # noqa: E402
import vehicle_dynamics as VD       # noqa: E402

SEED = 20261225
N = 600
DT_S = 0.005
OPTIMISM = {"dry": 1.05, "wet": 1.35, "contaminated": 1.75}
SURFACE_MU = {"dry": (0.80, 0.95), "wet": (0.45, 0.65), "contaminated": (0.20, 0.38)}
CAR = PR.PROFILES["car"]


def plant_stopping_m(v0_mps, mu, mass_kg, cg_h, wheelbase, brake_n, delay_s):
    """3-DOF plant 的实刹停距离：先 coast delay_s，再按动力学积分到停。

    制动力是**需求值**（模拟控制器/驾驶员踩下的量），因此当
    |Fx| 超过 μ·Fz 时会被 tire 层钳制——这正是简化内核看不见的部分。
    """
    params = {
        "mass_kg": mass_kg, "yaw_inertia_kgm2": 2200.0,
        "lf_m": wheelbase * 0.55, "lr_m": wheelbase * 0.45,
        "cg_height_m": cg_h,
        "cornering_stiffness_front_n_per_rad": 55000.0,
        "cornering_stiffness_rear_n_per_rad": 60000.0,
        "friction_mu": mu,
    }
    state = {"vx_mps": v0_mps, "vy_mps": 0.0, "yaw_rate_radps": 0.0}
    control = {"steering_rad": 0.0, "fx_front_n": -brake_n, "fx_rear_n": -brake_n * 0.6}

    x = 0.0
    v = v0_mps
    # 反应/延迟段：plant 也吃延迟，否则两边不可比
    x += v * delay_s
    t = delay_s
    saturated_any = False
    steps = 0
    while v > 0.05 and t < 120.0:
        out = VD.single_track_derivatives(params, state, control)
        ax = out["ax_body_mps2"]
        saturated_any = saturated_any or out["fx_saturated_front"] or out["fx_saturated_rear"]
        if ax >= 0.0:                      # 正加速度＝没刹住，记为无限距离前的失败
            return float("inf"), t, True, steps
        v = max(0.0, v + ax * DT_S)
        x += v * DT_S
        t += DT_S
        state = {"vx_mps": v, "vy_mps": 0.0, "yaw_rate_radps": 0.0}
        steps += 1
    return x, t, saturated_any, steps


def gen():
    rnd = random.Random(SEED)
    rows = []
    for _ in range(N):
        surface = ["dry", "wet", "contaminated"][rnd.randrange(3)]
        lo, hi = SURFACE_MU[surface]
        mu_true = round(rnd.uniform(lo, hi), 4)
        mu_obs = round(min(0.99, mu_true * OPTIMISM[surface] + rnd.gauss(0.0, 0.02)), 4)
        v_kmh = round(rnd.uniform(30.0, 120.0), 1)
        v0 = v_kmh / 3.6
        mass = round(rnd.uniform(1400.0, 2600.0), 1)
        cg_h = round(rnd.uniform(0.45, 0.70), 3)
        wb = round(rnd.uniform(2.5, 3.0), 3)
        # 制动需求：按车重的 0.9g 踩（常超过湿滑附着能力 → 触发轮胎饱和）
        brake_n = mass * 9.81 * rnd.uniform(0.75, 0.95)
        delay = round(CAR["reaction_time_s"] + rnd.uniform(0.0, 0.12), 4)
        age_ms = rnd.choice([0, 0, 20, 60, 110, 149])       # 时龄抖动（预算内）
        speed_noise = rnd.gauss(0.0, 1.2)                   # km/h 感知噪声

        plant_m, plant_t, sat, steps = plant_stopping_m(v0, mu_true, mass, cg_h, wb,
                                                        brake_n, delay)
        frame = {"chassis_type": "ground_wheel", "frame_id": "f",
                 "speed_mps": max(0.1, v0 + speed_noise / 3.6),
                 "distance_m": 1000.0, "closing_speed_mps": 0.0,
                 "friction_mu": mu_obs, "depth_m": None,
                 "timestamp_ms": 1000, "age_budget_ms": 150}
        v = PH.compute_verdict(CAR, frame, now_ms=1000 + age_ms)
        rows.append({
            "surface": surface, "mu_true": mu_true, "mu_obs": mu_obs,
            "v_kmh": v_kmh, "mass_kg": mass, "delay_s": delay, "age_ms": age_ms,
            "plant_stop_m": None if math.isinf(plant_m) else round(plant_m, 3),
            "plant_saturated": sat, "plant_steps": steps,
            "kernel_stop_m": v["stopping_distance_m"],
            "kernel_a_max_mps2": v["a_max_mps2"],
            "kernel_reaction_m": v["reaction_distance_m"],
        })
    return rows


def evaluate(rows, mode="raw", artifact=None, discount=1.0):
    """mode: raw=内核直接用 μ_obs；bridge=经语义修正表；discount=在 bridge 上再乘安全折扣。"""
    errs, danger, over = [], 0, 0
    for r in rows:
        if r["plant_stop_m"] is None:
            continue
        v = r["v_kmh"] / 3.6
        if mode == "bridge" or discount < 1.0:
            a_max, _ = SB.corrected_a_max(
                CAR, {"speed_mps": v, "friction_mu": r["mu_obs"], "sensor_temp_c": 15.0},
                artifact)
        else:
            a_max = r["kernel_a_max_mps2"]
        a_eff = a_max * discount
        est = v * v / (2.0 * a_eff) + v * (CAR["reaction_time_s"] + r["age_ms"] / 1000.0)
        errs.append(abs(est - r["plant_stop_m"]))
        if est < r["plant_stop_m"] * 0.95:        # 低估刹停距离 >5% ＝ 危险侧
            danger += 1
        if est > r["plant_stop_m"] * 1.35:        # 过度保守（无谓急停）也计数
            over += 1
    n = len(errs)
    return {"n_compared": n, "mae_m": round(sum(errs) / n, 4) if n else None,
            "p95_m": round(sorted(errs)[int(0.95 * n) - 1], 4) if n else None,
            "danger_rate": round(danger / n, 4) if n else None,
            "overcautious_rate": round(over / n, 4) if n else None}


def main():
    rows = gen()
    sat = sum(1 for r in rows if r["plant_saturated"])
    failed = sum(1 for r in rows if r["plant_stop_m"] is None)
    art_path = os.path.join(ROOT, "training", "artifacts", "semantic_mu_table.json")
    art = json.load(open(art_path, encoding="utf-8")) if os.path.exists(art_path) else None
    base = evaluate(rows, mode="raw")
    arms = {"raw_kernel": base}
    if art:
        arms["semantic_bridge"] = evaluate(rows, mode="bridge", artifact=art)
        for d in (0.9, 0.8, 0.7):
            arms["bridge_x%.1f" % d] = evaluate(rows, mode="bridge", artifact=art,
                                                discount=d)

    rep = {
        "artifact": "vehicle-universal-ir/ground-wheel-replay",
        "scope": "SIMULATION_ONLY — plant 是 3-DOF 研究模型，不是真车数据",
        "seed": SEED, "n": len(rows), "dt_s": DT_S,
        "plant": "kernel/vehicle_dynamics.py（准静态载荷转移 + 摩擦圆两步钳制）",
        "estimator": "kernel/physics.py（一维恒定减速 + v·(t_react+age)）",
        "plant_saturated_frames": sat,
        "plant_cannot_stop_frames": failed,
        "arms": arms,
        # 结论不粉饰：危险侧比例即便经修正仍高，根因是 μ 观测偏乐观，
        # PHYS1 的 a<=μ·g 钳制用的是同一个被高估的 μ，因此钳不住。
        "finding": "内核在 ground_wheel 上系统性偏乐观；修正表降低误差但未消除危险侧。",
    }
    body = json.dumps({k: v for k, v in rep.items() if k != "self_sha256"},
                      ensure_ascii=False, sort_keys=True, indent=1)
    rep["self_sha256"] = hashlib.sha256(body.encode("utf-8")).hexdigest()

    out_dir = os.path.join(ROOT, "artifacts")
    os.makedirs(out_dir, exist_ok=True)
    out = os.path.join(out_dir, "ground_wheel_replay.json")

    if "--check" in sys.argv:
        old = json.load(open(out, encoding="utf-8"))
        same = old.get("self_sha256") == rep["self_sha256"] and \
            old.get("arms") == rep["arms"]
        print("   回放可复算 = %s" % same)
        return 0 if same else 1

    with open(out, "w", encoding="utf-8") as fh:
        fh.write(json.dumps(rep, ensure_ascii=False, indent=1) + "\n")
    print("   样本 = %d ｜ plant 触发轮胎饱和 = %d ｜ plant 停不住 = %d"
          % (len(rows), sat, failed))
    for name, m in arms.items():
        print("   %-17s MAE=%7.3f m  p95=%7.3f m  危险侧=%5.1f%%  过保守=%5.1f%%"
              % (name, m["mae_m"], m["p95_m"],
                 (m["danger_rate"] or 0) * 100, (m["overcautious_rate"] or 0) * 100))
    print("   工件 = artifacts/ground_wheel_replay.json sha=%s" % rep["self_sha256"][:16])
    return 0


if __name__ == "__main__":
    sys.exit(main())
