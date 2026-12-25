"""扩展底盘：摩托（两轮）/固定翼/潜艇 的档案与输入适配器。

诚实边界：
  * 摩托 = ground_wheel 的两轮特化：μ 必填、最大减速受附着限制，但侧翻约束
    （倾角上限）目前只在 envelope 里表达，物理侧横摆动力学**未建模**。
  * 固定翼 = fixed_wing：地面滑跑段有 μ（跑道附着），空中段 μ=null 且减速
    能力远低于轮式——档案 max_decel 取空中值（保守），防空中"刹停"幻觉。
  * 潜艇 = marine：μ=null（水介质无地面附着概念），a_max 极低（水阻+推力反向），
    执行字段是压载/纵倾/倒车。深度用**独立字段 depth_m**（向下为正）：
    早期版本把深度以负值塞进 altitude_m，与 sensor_frame schema 的
    `altitude_m minimum: 0` 直接冲突（该违规由 tests/test_pipeline.py 的
    schema 校验抓出，已修；altitude_m 恢复“高于基准面且非负”原义）。
"""
from __future__ import annotations

import time

from physics import KernelError

MOTORCYCLE = {
    "profile_id": "urn:vehicle-ir:profile:motorcycle-250cc",
    "chassis_type": "ground_wheel", "mass_kg": 180, "max_speed_mps": 40.0,
    "max_decel_mps2": 6.0, "reaction_time_s": 0.25,
    "actuators": {"fields": ["brake_pct", "steer_deg", "lean_deg"],
                  "envelope": {"brake_pct": {"min": 0, "max": 100},
                               "steer_deg": {"min": -20, "max": 20},
                               "lean_deg": {"min": -35, "max": 35}}},
    "sim_only": True,
}

FIXED_WING = {
    "profile_id": "urn:vehicle-ir:profile:fixedwing-c172",
    "chassis_type": "fixed_wing", "mass_kg": 1100, "max_speed_mps": 65.0,
    "max_decel_mps2": 1.5, "reaction_time_s": 0.6,
    "actuators": {"fields": ["pitch_deg", "climb_rate_mps", "throttle_pct"],
                  "envelope": {"pitch_deg": {"min": -15, "max": 15},
                               "climb_rate_mps": {"min": -5, "max": 8},
                               "throttle_pct": {"min": 0, "max": 100}}},
    "sim_only": True,
}

SUBMARINE = {
    "profile_id": "urn:vehicle-ir:profile:submarine-uuv",
    "chassis_type": "marine", "mass_kg": 1500, "max_speed_mps": 8.0,
    "max_decel_mps2": 0.5, "reaction_time_s": 0.8,
    "actuators": {"fields": ["ballast_pct", "pitch_deg", "reverse_thrust_pct"],
                  "envelope": {"ballast_pct": {"min": 0, "max": 100},
                               "pitch_deg": {"min": -20, "max": 20},
                               "reverse_thrust_pct": {"min": 0, "max": 100}}},
    "sim_only": True,
}


def to_sensor_frame_fixed_wing(raw, age_budget_ms=150):
    """固定翼：airborne=True 时 μ 必须为 null（空中没有地面附着）。"""
    v = raw.get("speed_mps")
    if v is None:
        raise KernelError("ADP1 固定翼缺 speed_mps")
    airborne = bool(raw.get("airborne", True))
    mu = raw.get("friction_mu")
    if airborne and mu is not None:
        raise KernelError("ADP2 空中固定翼不得携带 friction_mu（附着是跑道属性）")
    ob = {"present": bool(raw.get("distance_m") is not None)}
    if ob["present"]:
        ob["distance_m"] = float(raw["distance_m"])
        ob["closing_speed_mps"] = float(raw.get("closing_speed_mps") or 0.0)
        if raw.get("target_class"):
            ob["target_class"] = str(raw["target_class"])
    return {
        "frame_id": "urn:vehicle-ir:frame:fw-%d" % int(time.time() * 1000 % 1e12),
        "chassis_type": "fixed_wing",
        "timestamp_ms": int(raw.get("timestamp_ms") or time.time() * 1000),
        "age_budget_ms": age_budget_ms,
        "speed_mps": round(float(v), 3),
        "accel_mps2": float(raw.get("accel_mps2") or 0.0),
        "obstacle": ob,
        "friction_mu": (None if airborne else float(mu)),
        "grade_deg": 0.0,
        "altitude_m": float(raw["altitude_m"]) if raw.get("altitude_m") is not None else None,
        "sensor_health": {"vision_ok": bool(raw.get("vision_ok", True)),
                          "thermal_ok": bool(raw.get("thermal_ok", True)),
                          "radar_ok": bool(raw.get("radar_ok", True)),
                          "imu_ok": bool(raw.get("imu_ok", True))},
    }


def to_sensor_frame_marine(raw, age_budget_ms=300):
    """潜艇：μ 恒 null；depth_m 以负值记入 altitude_m 并在 frame_id 前缀注明。"""
    v = raw.get("speed_mps")
    if v is None:
        raise KernelError("ADP1 潜艇缺 speed_mps")
    if raw.get("depth_m") is None:
        raise KernelError("ADP1 潜艇缺 depth_m（深度是潜艇第一安全量）")
    ob = {"present": bool(raw.get("distance_m") is not None)}
    if ob["present"]:
        ob["distance_m"] = float(raw["distance_m"])
        ob["closing_speed_mps"] = float(raw.get("closing_speed_mps") or 0.0)
        if raw.get("target_class"):
            ob["target_class"] = str(raw["target_class"])
    depth = float(raw["depth_m"])
    if depth < 0:
        raise KernelError("ADP2 depth_m 必须为正（深度向下为正的约定）")
    if raw.get("altitude_m") is not None:
        raise KernelError("ADP3 海洋底盘不得同时给 altitude_m 与 depth_m"
                          "（两者符号约定相反，混填必出错）")
    return {
        "frame_id": "urn:vehicle-ir:frame:sm-%d" % int(time.time() * 1000 % 1e12),
        "chassis_type": "marine",
        "timestamp_ms": int(raw.get("timestamp_ms") or time.time() * 1000),
        "age_budget_ms": age_budget_ms,
        "speed_mps": round(float(v), 3),
        "accel_mps2": float(raw.get("accel_mps2") or 0.0),
        "obstacle": ob,
        "friction_mu": None,
        "grade_deg": 0.0,
        "altitude_m": None,
        "depth_m": depth,                # 独立字段：不再挪用 altitude_m 记负深度
        "sensor_health": {"vision_ok": bool(raw.get("vision_ok", True)),
                          "thermal_ok": bool(raw.get("thermal_ok", True)),
                          "radar_ok": bool(raw.get("sonar_ok", True)),
                          "imu_ok": bool(raw.get("imu_ok", True))},
    }


INPUT_ADAPTERS_EXT = {"fixed_wing": to_sensor_frame_fixed_wing,
                      "marine": to_sensor_frame_marine}
