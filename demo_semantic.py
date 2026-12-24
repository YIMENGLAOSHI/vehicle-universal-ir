#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""demo_semantic.py — 语义反哺的裁决对照：同一湿滑场景，修正前 vs 修正后。

场景：重卡 90km/h，湿地（真 μ≈0.5），车载 μ 估计器给出 0.62（系统性偏高）。
纯算术内核用 mu_obs → 高估减速能力 → 危险。
语义修正器把 μ 拉回 → 停车距离变长 → 裁决更悲观（更安全）。
修正只动参数估计，PHYS1 上限与慢/快车道纪律一律不变。
"""
import json
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "kernel"))

from adapters import to_sensor_frame_ground_wheel  # noqa: E402
from arbiter import build_command  # noqa: E402
from physics import compute_verdict  # noqa: E402
from semantic_bridge import ARTIFACT, corrected_a_max, load_artifact  # noqa: E402

TRUCK = {"profile_id": "truck", "chassis_type": "ground_wheel", "mass_kg": 12000,
         "max_speed_mps": 33.0, "max_decel_mps2": 5.0, "reaction_time_s": 0.5,
         "actuators": {"fields": ["brake_pct", "steer_deg"],
                       "envelope": {"brake_pct": {"min": 0, "max": 100},
                                    "steer_deg": {"min": -25, "max": 25}}},
         "sim_only": True}

art, why = load_artifact()
assert art is not None, why
print("   语义工件 = %s（完整性校验通过）" % os.path.basename(ARTIFACT))
print("   蒸馏指标:", json.dumps(art["metrics"], ensure_ascii=False))

frame = to_sensor_frame_ground_wheel(
    {"speed_mps": 25.0, "distance_m": 55.0, "closing_speed_mps": 25.0,
     "friction_mu": 0.62, "timestamp_ms": 1000})

# 修正前：内核用 mu_obs
v_raw = compute_verdict(TRUCK, frame)
# 修正后：语义 μ → 重算裁决（PHYS1 上限与档案值两条硬线不变）
a_max2, info = corrected_a_max(TRUCK, frame, art)
frame2 = dict(frame)
frame2["friction_mu"] = info["mu_used"]
v2 = compute_verdict(TRUCK, frame2)
c_raw = build_command(v_raw, TRUCK)
c2 = build_command(v2, TRUCK)

print()
print("   %-14s %10s %10s %8s %s" % ("", "a_max", "停车距离", "余量", "severity"))
print("   %-14s %10.1f %10.1f %8.1f %s" % ("修正前(μ_obs)", v_raw["a_max_mps2"],
      v_raw["stopping_distance_m"], v_raw["margin_m"], v_raw["severity"]))
print("   %-14s %10.1f %10.1f %8.1f %s" % ("修正后(语义)", v2["a_max_mps2"],
      v2["stopping_distance_m"], v2["margin_m"], v2["severity"]))
print()
print("   μ: %.3f → %.3f (%s%s)  指令: %s → %s"
      % (0.62, info["mu_used"], info["source"],
         "（钳制触发）" if info.get("clamped") else "",
         c_raw["payload"], c2["payload"]))
print("   修正来源 = %s（inferred，非观测）；PHYS1 上限 = %.2f m/s²（不可逾越）"
      % (info["source"], info["phys1_ceiling"]))
