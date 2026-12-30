#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""observation_mapper.py — VehicleObservation v0.3 → SensorFrame v0.1 显式映射层。

位置：`ObservationGate.accept()` 之后、内核唯一入口 `SensorFrame` 之前。
对应方案 §2.2 的 "Observation-to-SensorFrame Mapper"。

## 为什么需要它，以及为什么它**不是**全映射

逐字段比对两份 Schema 后的实测结论（不是推测）：

| SensorFrame 必填 | observation-v0.3 是否提供 | 处理 |
|---|---|---|
| `timestamp_ms` | 有 `timestamp_ns` | 可映射（MAP6 记录双向时间戳） |
| `speed_mps` | 有 `vx_mps`/`vy_mps` | 可导出（矢量模，MAP7） |
| `frame_id` | 有 | 可映射 |
| `chassis_type` | **无** | 必须由调用方显式声明（MAP2） |
| `accel_mps2` | **无** | 单帧不可导出；需上一帧或外部测量，否则 MAP3 拒绝 |
| `obstacle` | **无** | 契约里完全没有该字段；需外部提供，否则 MAP4 拒绝 |
| `age_budget_ms` | **无** | 由档案/调用方给（MAP2 校验范围） |

`ground_wheel` 还额外要求 `friction_mu`（Schema 注明"必填"），observation 同样不提供 → MAP9。

**本模块的立命之本**：绝不为这些缺口编造看似合理的默认值。
现有已冻结适配器里存在 `raw.get("accel_mps2") or 0.0` 与
`raw.get("timestamp_ms") or time.time()*1000` 两式，后者会把陈旧帧打上"现在"的时间戳、
从而绕过 `age_budget_ms` 时龄判据；本模块不复现该行为，也不改动冻结适配器
（改动需走黄金往返向量门禁，属另一 PR）。

## 规则来源（方案 §2.3）

1. 不得仅凭字段名称推断单位 → MAP5
2. 不得把缺失值直接填成零 → MAP3 / MAP4 / MAP8 / MAP9
3. 不得把坐标系未知的数据当作已完成转换的数据 → MAP6（只搬运数值，**不做**坐标变换；
   若目标帧与源帧不同，必须显式给出旋转，否则 MAP6 拒绝）
4. 映射失败必须返回明确错误或不可用状态 → 全部拒绝路径带 MAP* 标签
"""
from __future__ import annotations

import hashlib
import json
import math

MAPPING_VERSION = "0.1.0"
SOURCE_SCHEMA_VERSION = "0.3"
TARGET_SCHEMA = "urn:vehicle-ir:frame.v0.1.schema.json"

CHASSIS_TYPES = ("ground_wheel", "rotorcraft", "fixed_wing", "marine", "legged")
OBS_STATE_KEYS = ("x_m", "y_m", "vx_mps", "vy_mps", "yaw_rad", "yaw_rate_radps")

# 明确禁止"按名字猜单位"的裸字段：出现即拒绝，而不是善意换算
AMBIGUOUS_UNIT_KEYS = ("speed", "velocity", "accel", "acceleration", "distance",
                       "x", "y", "yaw", "timestamp", "time")


class MappingRejected(ValueError):
    """观测无法忠实映射为 SensorFrame。`.code` 供测试与回执断言使用。"""

    def __init__(self, code, message, missing=None):
        super().__init__("%s %s" % (code, message))
        self.code = code
        self.missing = list(missing or [])


def source_fingerprint(observation) -> str:
    """同一原始输入必须产生同一指纹（方案 §2.4 追溯项）。"""
    blob = json.dumps(observation, sort_keys=True, separators=(",", ":"), ensure_ascii=False)
    return hashlib.sha256(blob.encode("utf-8")).hexdigest()


def _require_state(obs):
    st = obs.get("state")
    if not isinstance(st, dict):
        raise MappingRejected("MAP1", "state 缺失或非对象")
    miss = [k for k in OBS_STATE_KEYS if k not in st]
    if miss:
        raise MappingRejected("MAP1", "state 缺字段，不猜默认值", miss)
    for k in OBS_STATE_KEYS:
        if isinstance(st[k], bool) or not isinstance(st[k], (int, float)):
            raise MappingRejected("MAP1", "state.%s 非数值" % k)
        if not math.isfinite(st[k]):
            raise MappingRejected("MAP1", "state.%s 非有限数值" % k)
    return st


def _reject_ambiguous_units(obs):
    """规则 1：不得仅凭字段名称推断单位。"""
    hits = [k for k in AMBIGUOUS_UNIT_KEYS if k in obs]
    st = obs.get("state") or {}
    hits += ["state.%s" % k for k in AMBIGUOUS_UNIT_KEYS if k in st]
    if hits:
        raise MappingRejected("MAP5", "出现无单位后缀的裸字段，拒绝按名字猜单位", hits)


def _speed_from_state(st, frame_rot):
    """规则 3：矢量模与帧无关，可直接导出；但分解到车体系需要显式旋转。"""
    return math.hypot(st["vx_mps"], st["vy_mps"])


def _accel_from_previous(obs, previous, max_dt_ms=500):
    if not isinstance(previous, dict):
        return None
    if previous.get("clock_domain") != obs.get("clock_domain"):
        raise MappingRejected("MAP6", "前后帧时钟域不一致，不得差分求加速度")
    if previous.get("frame_id") != obs.get("frame_id"):
        raise MappingRejected("MAP6", "前后帧坐标系不一致，不得差分求加速度")
    dt_ns = int(obs["timestamp_ns"]) - int(previous["timestamp_ns"])
    if dt_ns <= 0:
        raise MappingRejected("MAP6", "前帧时间不早于当前帧，序列异常")
    dt_ms = dt_ns / 1e6
    if dt_ms > max_dt_ms:
        raise MappingRejected("MAP6", "前后帧间隔 %.1fms 超过差分上限 %dms"
                              % (dt_ms, max_dt_ms))
    s_now = _speed_from_state(obs["state"], None)
    s_prev = _speed_from_state(previous["state"], None)
    return (s_now - s_prev) / (dt_ns / 1e9)


def map_observation(observation, *, chassis_type, now_ns,
                    accel_mps2=None, previous=None, obstacle=None,
                    friction_mu=None, age_budget_ms=150,
                    target_frame_rotations=None, require_explicit_health=True):
    """把一条已通过 ObservationGate 的观测映射为 SensorFrame。

    返回 (frame, receipt)。任何缺口都抛 MappingRejected，绝不静默补零。
    """
    if not isinstance(observation, dict):
        raise MappingRejected("MAP1", "observation 非对象")
    if observation.get("schema_version") != SOURCE_SCHEMA_VERSION:
        raise MappingRejected("MAP1", "只支持 observation schema_version=%s，收到 %r"
                              % (SOURCE_SCHEMA_VERSION, observation.get("schema_version")))
    if chassis_type not in CHASSIS_TYPES:
        raise MappingRejected("MAP2", "chassis_type 不在枚举内", [str(chassis_type)])
    if not isinstance(age_budget_ms, int) or not (1 <= age_budget_ms <= 500):
        raise MappingRejected("MAP2", "age_budget_ms 必须是 1..500 的整数", [str(age_budget_ms)])

    _reject_ambiguous_units(observation)
    st = _require_state(observation)

    # ---- 时间：只做单位换算，不换算时钟域；两者都留痕 ----
    ts_ns = observation.get("timestamp_ns")
    if isinstance(ts_ns, bool) or not isinstance(ts_ns, (int, float)):
        raise MappingRejected("MAP6", "timestamp_ns 非整数")
    ts_ns = int(ts_ns)
    now_ns = int(now_ns)
    if ts_ns > now_ns:
        raise MappingRejected("MAP6", "观测时间戳在未来，时钟不可信")
    ts_ms = ts_ns // 1_000_000          # 向下取整：不抬高新鲜度
    age_ms = (now_ns - ts_ns) // 1_000_000
    if age_ms > age_budget_ms:
        raise MappingRejected("MAP6", "映射时已超龄 %dms > 预算 %dms" % (age_ms, age_budget_ms))

    # ---- 坐标系：本模块不擅自旋转到未知基 ----
    frame_rot = target_frame_rotations or {}
    if frame_rot:
        raise MappingRejected("MAP6", "v0.1 未实现旋转适配；坐标系变换必须显式另做，"
                                      "不接受把源帧数值当作目标帧数值")

    speed = _speed_from_state(st, frame_rot)

    # ---- accel：单帧不可导出 ----
    a = accel_mps2
    if a is None and previous is not None:
        a = _accel_from_previous(observation, previous)
    if a is None:
        raise MappingRejected("MAP3",
                              "SensorFrame 必填 accel_mps2，但 observation-v0.3 无该字段；"
                              "需提供 accel_mps2 或上一帧 previous，不得默认 0.0")
    if isinstance(a, bool) or not isinstance(a, (int, float)) or not math.isfinite(a):
        raise MappingRejected("MAP3", "accel_mps2 非有限数值")

    # ---- obstacle：契约里根本没有 ----
    if obstacle is None:
        raise MappingRejected("MAP4",
                              "SensorFrame 必填 obstacle，但 observation-v0.3 无该字段；"
                              "必须由障碍物检测源显式提供，**不得因缺字段而声称无障碍物**")
    if not isinstance(obstacle, dict) or "present" not in obstacle:
        raise MappingRejected("MAP4", "obstacle 必须是含 present 的对象")
    if not isinstance(obstacle["present"], bool):
        raise MappingRejected("MAP4", "obstacle.present 必须是布尔")
    ob = {"present": obstacle["present"]}
    for k in ("distance_m", "closing_speed_mps"):
        if obstacle.get(k) is not None:
            v = float(obstacle[k])
            if v < 0:
                raise MappingRejected("MAP4", "%s 为负，物理上不可能" % k)
            ob[k] = v
    if obstacle.get("target_class"):
        tc = str(obstacle["target_class"])
        if len(tc) < 2:
            raise MappingRejected("MAP4", "target_class 长度不足 2")
        ob["target_class"] = tc
    if obstacle["present"] and "distance_m" not in ob:
        raise MappingRejected("MAP4", "声称有障碍物却无 distance_m")

    # ---- ground_wheel 必须有 μ ----
    if chassis_type == "ground_wheel":
        if friction_mu is None:
            raise MappingRejected("MAP9", "ground_wheel 必填 friction_mu，observation 不提供")
        if not (0.0 <= float(friction_mu) <= 2.0):
            raise MappingRejected("MAP9", "friction_mu 超出 0..2")
        friction_mu = float(friction_mu)

    # ---- health -> sensor_health：不声称每个传感器都好 ----
    sensor_health = None
    hs = (observation.get("health") or {}).get("status")
    diags = (observation.get("health") or {}).get("diagnostics") or []
    known = {"vision_ok", "thermal_ok", "radar_ok", "imu_ok"}
    named = [d for d in diags if d in known]
    if hs == "ok" and not diags:
        sensor_health = None          # 只知道整体 ok，无法归因到具体传感器
    elif named:
        bad = {d for d in diags if d in known}
        sensor_health = {k: (k not in bad) for k in known}
    if sensor_health is None and require_explicit_health:
        raise MappingRejected(
            "MAP8", "无法把整体 health=%r 忠实拆成 per-sensor 标志；"
                    "现有适配器用 raw.get('vision_ok', True) 默认全好，本模块不复现。"
                    "请提供带具体传感器标签的 diagnostics，或以 require_explicit_health=False "
                    "显式接受该字段缺省" % hs)

    frame = {
        "frame_id": observation["frame_id"],
        "chassis_type": chassis_type,
        "timestamp_ms": ts_ms,
        "age_budget_ms": age_budget_ms,
        "speed_mps": round(speed, 3),
        "accel_mps2": round(float(a), 4),
        "obstacle": ob,
        "friction_mu": friction_mu,
    }
    if sensor_health is not None:
        frame["sensor_health"] = sensor_health
    if chassis_type == "rotorcraft":
        frame["altitude_m"] = None
    if frame_rot:
        frame["sensor_health"] = frame.get("sensor_health")

    receipt = {
        "mapping_version": MAPPING_VERSION,
        "source_schema_version": SOURCE_SCHEMA_VERSION,
        "target_schema": TARGET_SCHEMA,
        "source_hash": source_fingerprint(observation),
        "validation_status": "MAPPED",
        "clock_domain": observation.get("clock_domain"),
        "timestamp_ns": ts_ns,
        "timestamp_ms": ts_ms,
        "age_ms_at_mapping": age_ms,
        "sequence": int(observation["sequence"]),
        "derived_fields": {"speed_mps": "hypot(vx_mps, vy_mps)"},
        "externally_supplied": {"accel_mps2": "caller" if accel_mps2 is not None else "previous_frame",
                                "obstacle": "caller",
                                "friction_mu": "caller" if friction_mu is not None else None},
        "not_mapped": {
            "state_covariance": "observation.uncertainty.covariance 是位姿/速度不确定度，"
                                "与 SensorFrame.friction_sigma（附着系数标准差）不是同一量，"
                                "不得搬运或换算",
            "x_m/y_m/yaw_rad/yaw_rate_radps": "SensorFrame v0.1 无对应字段；保留在源观测内，不塞进帧",
        },
    }
    return frame, receipt
