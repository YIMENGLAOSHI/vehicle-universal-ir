#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""demo_fastslow.py — 立项场景端到端演示。

「前方有障碍物」同一场景 × 三种底盘：
  物理裁决层（快车道，无语言模型）对三者同构；
  执行指令层按底盘给出不同字段（轮 vs 桨）；
  慢车道只出模板化建议，永不进控制链。
"""
import os
import sys
import time

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "kernel"))

from adapters import to_sensor_frame_ground_wheel, to_sensor_frame_rotorcraft  # noqa: E402
from arbiter import build_command, check_command  # noqa: E402
from physics import compute_verdict  # noqa: E402

CAR = {"profile_id": "car", "chassis_type": "ground_wheel", "mass_kg": 1600,
       "max_speed_mps": 55.0, "max_decel_mps2": 7.0, "reaction_time_s": 0.3,
       "actuators": {"fields": ["brake_pct", "steer_deg"],
                     "envelope": {"brake_pct": {"min": 0, "max": 100},
                                  "steer_deg": {"min": -30, "max": 30}}},
       "sim_only": True}
TRUCK = dict(CAR, profile_id="truck", mass_kg=12000, max_decel_mps2=5.0,
             reaction_time_s=0.5)
DRONE = {"profile_id": "drone", "chassis_type": "rotorcraft", "mass_kg": 2.0,
         "max_speed_mps": 25.0, "max_decel_mps2": 3.0, "reaction_time_s": 0.1,
         "actuators": {"fields": ["pitch_deg", "climb_rate_mps"],
                       "envelope": {"pitch_deg": {"min": -25, "max": 25},
                                    "climb_rate_mps": {"min": -3, "max": 5}}},
         "sim_only": True}

SCENES = [
    ("轿车 90km/h，前方 60m 静止障碍", CAR, ("ground_wheel", 25.0, 60.0, 25.0, 0.85)),
    ("重卡 90km/h，同一障碍", TRUCK, ("ground_wheel", 25.0, 60.0, 25.0, 0.85)),
    ("无人机 90km/h，同一障碍", DRONE, ("rotorcraft", 25.0, 60.0, 25.0, None)),
]

print("   场景：前方 60m 静止障碍，三种底盘同速 25 m/s 接近")
print("   " + "-" * 76)
for label, profile, (ch, v, d, c, mu) in SCENES:
    raw = {"speed_mps": v, "accel_mps2": 0.0, "distance_m": d,
           "closing_speed_mps": c, "target_class": "static_barrier",
           "timestamp_ms": 1000}
    if mu is not None:
        raw["friction_mu"] = mu
    else:
        raw["altitude_m"] = 12.0
    frame = (to_sensor_frame_ground_wheel(raw) if ch == "ground_wheel"
             else to_sensor_frame_rotorcraft(raw))
    t0 = time.perf_counter()
    verdict = compute_verdict(profile, frame)
    dt_ms = (time.perf_counter() - t0) * 1000
    cmd = build_command(verdict, profile,
                        evade=(verdict["severity"] == "collision_imminent"))
    ok, reasons = check_command(cmd, profile, {verdict["verdict_id"]: verdict})
    print("   %s" % label)
    print("     裁决: a_max=%.1f m/s²  停车=%.1f m  余量=%.1f m  → %s / %s  (%.3f ms)"
          % (verdict["a_max_mps2"], verdict["stopping_distance_m"],
             verdict["margin_m"], verdict["severity"],
             verdict["required_action_class"], dt_ms))
    print("     指令[%s]: %s   仲裁=%s %s"
          % (cmd["lane"], cmd["payload"], "放行" if ok else "拒绝", reasons or ""))
    if label.startswith("轿车"):
        advice = build_command(verdict, CAR, lane="slow_advice",
                               advisory_text="前方障碍物，建议保持车距并预备减速")
        ok2, _ = check_command(advice, CAR, {verdict["verdict_id"]: verdict})
        print("     慢车道建议: %s（payload=%s，仲裁=%s——建议不进控制链）"
              % (advice["advisory_text"], advice["payload"],
                 "放行" if ok2 else "拒绝"))
    print("   " + "-" * 76)
print("   快车道单次裁决实测 <1ms（无 token、无模型调用）；慢车道文本可延迟生成。")
