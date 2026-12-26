#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""adapters.py — 输入/输出两端按底盘冻结的适配器（解耦的另一端）。

输入适配器：各底盘的原始传感器口径（轮速/旋翼转速/IMU/测距）→ 归一 SensorFrame。
输出适配器：PhysicsVerdict + 仲裁结果 → 该底盘的执行口径。

冻结含义：本文件的字段映射一旦发布即冻结，改动必须过黄金往返向量门禁——
这正是 score-universal-ir「规则即数据、适配器冻结」的迁移。
"""
from __future__ import annotations

import time

from physics import KernelError


def to_sensor_frame_ground_wheel(raw, age_budget_ms=150):
    """轮式底盘原始口径 -> SensorFrame。

    raw 期望键：speed_kmh 或 speed_mps、wheel_speed_rpm、accel_mps2、
                distance_m、closing_speed_mps、target_class、friction_mu、
                grade_deg、vision_ok/radar_ok/imu_ok
    """
    v = raw.get("speed_mps")
    if v is None and raw.get("speed_kmh") is not None:
        v = raw["speed_kmh"] / 3.6
    if v is None:
        raise KernelError("ADP1 轮式原始数据缺 speed（km/h 或 m/s）")
    if raw.get("friction_mu") is None:
        raise KernelError("ADP1 轮式原始数据缺 friction_mu 估计")
    ob = {"present": bool(raw.get("distance_m") is not None)}
    if ob["present"]:
        ob["distance_m"] = float(raw["distance_m"])
        ob["closing_speed_mps"] = float(raw.get("closing_speed_mps") or 0.0)
        if raw.get("target_class"):
            ob["target_class"] = str(raw["target_class"])
    return {
        "frame_id": "urn:vehicle-ir:frame:gw-%d" % int(time.time() * 1000 % 1e12),
        "chassis_type": "ground_wheel",
        "timestamp_ms": int(raw.get("timestamp_ms") or time.time() * 1000),
        "age_budget_ms": age_budget_ms,
        "speed_mps": round(float(v), 3),
        "accel_mps2": float(raw.get("accel_mps2") or 0.0),
        "obstacle": ob,
        "friction_mu": float(raw["friction_mu"]),
        # σ 透传：观测契约里的协方差要能一路走到判据，否则「考虑不确定性」只是文档措辞。
        "friction_sigma": (None if raw.get("friction_sigma") is None
                           else float(raw["friction_sigma"])),
        "grade_deg": float(raw.get("grade_deg") or 0.0),
        "altitude_m": None,
        "sensor_health": {
            "vision_ok": bool(raw.get("vision_ok", True)),
            "thermal_ok": bool(raw.get("thermal_ok", True)),
            "radar_ok": bool(raw.get("radar_ok", True)),
            "imu_ok": bool(raw.get("imu_ok", True)),
        },
    }


def to_sensor_frame_rotorcraft(raw, age_budget_ms=150):
    """旋翼底盘原始口径 -> SensorFrame。旋翼没有地面 μ，friction_mu=null。"""
    v = raw.get("speed_mps")
    if v is None:
        raise KernelError("ADP1 旋翼原始数据缺 speed_mps（GNSS/IMU 融合速度）")
    ob = {"present": bool(raw.get("distance_m") is not None)}
    if ob["present"]:
        ob["distance_m"] = float(raw["distance_m"])
        ob["closing_speed_mps"] = float(raw.get("closing_speed_mps") or 0.0)
        if raw.get("target_class"):
            ob["target_class"] = str(raw["target_class"])
    return {
        "frame_id": "urn:vehicle-ir:frame:rc-%d" % int(time.time() * 1000 % 1e12),
        "chassis_type": "rotorcraft",
        "timestamp_ms": int(raw.get("timestamp_ms") or time.time() * 1000),
        "age_budget_ms": age_budget_ms,
        "speed_mps": round(float(v), 3),
        "accel_mps2": float(raw.get("accel_mps2") or 0.0),
        "obstacle": ob,
        "friction_mu": None,
        "grade_deg": 0.0,
        "altitude_m": float(raw["altitude_m"]) if raw.get("altitude_m") is not None else None,
        "sensor_health": {
            "vision_ok": bool(raw.get("vision_ok", True)),
            "thermal_ok": bool(raw.get("thermal_ok", True)),
            "radar_ok": bool(raw.get("radar_ok", True)),
            "imu_ok": bool(raw.get("imu_ok", True)),
        },
    }


INPUT_ADAPTERS = {"ground_wheel": to_sensor_frame_ground_wheel,
                  "rotorcraft": to_sensor_frame_rotorcraft}

# 输出适配器由 arbiter.build_command 按 chassis_type 分派（见 arbiter）。
# 本模块保留注册表以便新增底盘（fixed_wing/marine/legged 为预留位，不假装已实现）。
OUTPUT_ADAPTERS = {"ground_wheel": "arbiter.build_command",
                   "rotorcraft": "arbiter.build_command"}
