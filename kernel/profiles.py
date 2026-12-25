#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""profiles.py — 底盘档案的单一注册表。

为什么单独一个文件：此前 car/truck/drone 的数值散在 demo_fastslow.py 与
tests/test_kernel.py 里（同一份数字抄了两遍），加底盘就会出现"两处不一致"。
演示管道、测试、向量都从这里取，档案改动会立刻在所有链路同时生效。

诚实边界：全部 sim_only=true——v0.1 没有任何档案上过真实硬件，
上硬件前必须按 §HON2 重新登记实测 max_decel 与反应时间。
"""
from __future__ import annotations

from adapters_ext import FIXED_WING, MOTORCYCLE, SUBMARINE

CAR = {"profile_id": "urn:vehicle-ir:profile:car-sedan",
       "chassis_type": "ground_wheel", "mass_kg": 1600,
       "max_speed_mps": 55.0, "max_decel_mps2": 7.0, "reaction_time_s": 0.3,
       "actuators": {"fields": ["brake_pct", "steer_deg"],
                     "envelope": {"brake_pct": {"min": 0, "max": 100},
                                  "steer_deg": {"min": -30, "max": 30}}},
       "sim_only": True}

TRUCK = {"profile_id": "urn:vehicle-ir:profile:truck-12t",
         "chassis_type": "ground_wheel", "mass_kg": 12000,
         "max_speed_mps": 33.0, "max_decel_mps2": 5.0, "reaction_time_s": 0.5,
         "actuators": {"fields": ["brake_pct", "steer_deg"],
                       "envelope": {"brake_pct": {"min": 0, "max": 100},
                                    "steer_deg": {"min": -25, "max": 25}}},
         "sim_only": True}

DRONE = {"profile_id": "urn:vehicle-ir:profile:drone-quad",
         "chassis_type": "rotorcraft", "mass_kg": 2.0,
         "max_speed_mps": 25.0, "max_decel_mps2": 3.0, "reaction_time_s": 0.1,
         "actuators": {"fields": ["pitch_deg", "climb_rate_mps"],
                       "envelope": {"pitch_deg": {"min": -25, "max": 25},
                                    "climb_rate_mps": {"min": -3, "max": 5}}},
         "sim_only": True}

PROFILES = {"car": CAR, "truck": TRUCK, "drone": DRONE,
            "motorcycle": MOTORCYCLE, "fixed_wing": FIXED_WING,
            "submarine": SUBMARINE}

# 每类底盘用哪种线格式下发（与 adapters_out 的能力一致，不假装通用）
WIRE_BY_CHASSIS = {"ground_wheel": "can", "motorcycle": "can",
                   "marine": "can", "rotorcraft": "mavlink",
                   "fixed_wing": "mavlink"}


def get(key_or_chassis):
    """按档案键取档案；只给底盘名时取该底盘的默认代表档案。"""
    if key_or_chassis in PROFILES:
        return PROFILES[key_or_chassis]
    hits = [p for p in PROFILES.values() if p["chassis_type"] == key_or_chassis]
    if len(hits) == 1:
        return hits[0]
    if hits:
        return PROFILES["car"] if key_or_chassis == "ground_wheel" else hits[0]
    raise KeyError("未知档案或底盘 %r，可选 %s"
                   % (key_or_chassis, sorted(PROFILES)))
