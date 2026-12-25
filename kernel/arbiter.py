#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""arbiter.py — 唯一控制出口（技术方案 §6.1 的软件化镜像）。

职责：
  1. 白名单：payload 字段必须在 profile.actuators.fields 内（不认识的一律拒）；
  2. 包络：数值必须在 envelope {min,max} 内；
  3. 车道纪律（SLOW1）：slow_advice 指令不得携带任何执行字段——
     LLM/大模型的一切输出只能是「受限建议」，永远不直接驱动执行器；
  4. 出处纪律（ARB1）：fast_override 必须引用一条 deterministic_kernel 裁决；
  5. 升级转换：severity=collision_imminent 且底盘具备规避能力（envelope 含
     steer_deg 或 climb_rate_mps）时，允许把 stop 升级为 evade——但这是
     **仲裁器的显式策略**，不是内核的猜测。

诚实边界：本模块是软件层纪律镜像；真正的车规仲裁（ASIL-D MCU、心跳、防误切）
属于技术方案 §3.3 的硬件域，本仓不假装具备。
"""
from __future__ import annotations


class ArbiterError(Exception):
    """指令越权/越界/出处不明，拒绝下发。"""


# v0.2 档位归一表：动作档以 a_target/a_max 分数定义，跨底盘可比。
# 此前「decel」在轮式=40% 制动、潜艇=满倒车——同名不同义，正是这表要消除的。
# 说明：分数→执行量的换算按各底盘执行器的线性近似（pct ≈ a_frac），
# 非线性执行特性（如水阻力）上真机前按 §HON2 实测重新登记。
TIER_A_FRAC = {
    "maintain": 0.0,
    "decel": 0.4,
    "evade": 0.6,   # 规避是复合动作（制动+转向），0.6 仅指其制动分量
    "brake_max": 1.0,
    "stop": 1.0,
}


def effective_action(verdict, profile, lane="fast_override", evade=False):
    """该指令最终执行的动作级（stop→evade 的唯一判定处）。

    与 build_command 共用同一个函数：管道/回执想显示"到底做了什么"时，
    不许再抄一遍规则（抄一遍就会漂）。
    """
    action = verdict["required_action_class"]
    if (action == "stop" and lane != "slow_advice" and evade
            and verdict["severity"] == "collision_imminent"):
        return "evade"
    return action


def build_command(verdict, profile, lane="fast_override",
                  advisory_text=None, evade=False):
    """verdict(+profile) -> ActuationCommand。执行字段由输出适配器按底盘填。"""
    chassis = verdict["chassis_type"]
    fields = set(profile["actuators"]["fields"])

    action = effective_action(verdict, profile, lane=lane, evade=evade)

    # 慢车道：只出建议文本，永不携带执行字段（SLOW1 的构造侧保证）
    if lane == "slow_advice":
        cmd = {
            "command_id": "urn:vehicle-ir:cmd:" + verdict["verdict_id"].split(":")[-1],
            "verdict_ref": verdict["verdict_id"],
            "chassis_type": chassis,
            "lane": lane,
            "a_target_frac": TIER_A_FRAC.get("maintain", 0.0),
            "payload": {},
            "advisory_text": advisory_text or "前方状况注意，建议减速保持距离",
        }
        return cmd

    payload = {}
    if chassis == "ground_wheel":
        env = profile["actuators"].get("envelope", {})
        brake_max = env.get("brake_pct", {}).get("max", 100)
        if action in ("decel",):
            payload["brake_pct"] = round(TIER_A_FRAC["decel"] * brake_max, 1)
        elif action in ("brake_max", "stop"):
            payload["brake_pct"] = brake_max
        elif action == "evade":
            steer_env = env.get("steer_deg", {})
            payload["brake_pct"] = round(TIER_A_FRAC["evade"] * brake_max, 1)
            payload["steer_deg"] = steer_env.get("max", 0) * (1 if evade else 0)
        # maintain -> 空 payload（保持即无新指令）
    elif chassis == "rotorcraft":
        env = profile["actuators"].get("envelope", {})
        if action in ("decel", "brake_max", "stop"):
            payload["pitch_deg"] = env.get("pitch_deg", {}).get("min", -10)
            if action in ("brake_max", "stop"):
                payload["climb_rate_mps"] = env.get("climb_rate_mps", {}).get("max", 2.0)
        elif action == "evade":
            payload["pitch_deg"] = env.get("pitch_deg", {}).get("min", -10)
            payload["climb_rate_mps"] = env.get("climb_rate_mps", {}).get("max", 2.0)
    elif chassis == "fixed_wing":
        env = profile["actuators"].get("envelope", {})
        if action in ("decel", "brake_max", "stop"):
            payload["throttle_pct"] = env.get("throttle_pct", {}).get("min", 0)
            if action in ("brake_max", "stop"):
                payload["climb_rate_mps"] = env.get("climb_rate_mps", {}).get("max", 5.0)
        elif action == "evade":
            payload["throttle_pct"] = env.get("throttle_pct", {}).get("min", 0)
            payload["pitch_deg"] = env.get("pitch_deg", {}).get("max", 15)
            payload["climb_rate_mps"] = env.get("climb_rate_mps", {}).get("max", 8.0)
    elif chassis == "marine":
        env = profile["actuators"].get("envelope", {})
        rt_max = env.get("reverse_thrust_pct", {}).get("max", 100)
        if action in ("decel",):
            # v0.2 归一：decel 一档跨底盘同为 0.4·a_max（此前潜艇给满倒车，
            # 与轮式 40% 不可比——满倒车是 stop 档的事）
            payload["reverse_thrust_pct"] = round(TIER_A_FRAC["decel"] * rt_max, 1)
        elif action in ("brake_max", "stop"):
            payload["reverse_thrust_pct"] = rt_max
        elif action == "evade":
            payload["reverse_thrust_pct"] = rt_max
            payload["ballast_pct"] = env.get("ballast_pct", {}).get("max", 100)
            payload["pitch_deg"] = env.get("pitch_deg", {}).get("max", 20)

    allowed = {"command_id", "verdict_ref", "chassis_type", "lane", "payload",
               "advisory_text", "a_target_frac"}
    cmd = {
        "command_id": "urn:vehicle-ir:cmd:" + verdict["verdict_id"].split(":")[-1],
        "verdict_ref": verdict["verdict_id"],
        "chassis_type": chassis,
        "lane": lane,
        "a_target_frac": TIER_A_FRAC.get(effective_action(verdict, profile, lane, evade), 0.0),
        "payload": payload,
    }
    if advisory_text is not None:
        cmd["advisory_text"] = advisory_text
    for k in cmd:
        if k not in allowed:
            raise ArbiterError("字段越权: %s" % k)
    return cmd


def check_command(cmd, profile, verdicts_by_id):
    """仲裁：四条纪律全部通过才放行。返回 (ok, 原因列表)。"""
    reasons = []
    chassis = cmd["chassis_type"]
    fields = set(profile["actuators"]["fields"])
    envelope = profile["actuators"].get("envelope", {})

    # SLOW1 车道纪律
    if cmd["lane"] == "slow_advice":
        if cmd.get("payload"):
            reasons.append("SLOW1 slow_advice 携带执行字段 %s——建议永远不进控制链"
                           % sorted(cmd["payload"]))
        if not cmd.get("advisory_text"):
            reasons.append("SLOW1 slow_advice 缺模板化建议文本")
        return (not reasons), reasons

    # ARB1 出处纪律
    v = verdicts_by_id.get(cmd["verdict_ref"])
    if v is None:
        reasons.append("ARB1 fast_override 引用的裁决不存在或不可追溯")
    else:
        if v.get("computed_by") != "deterministic_kernel" or not v.get("no_llm"):
            reasons.append("ARB1 fast_override 出处不是确定性内核")

    # 白名单 + 包络
    for k, val in (cmd.get("payload") or {}).items():
        if k not in fields:
            reasons.append("ARB2 字段 %s 不在该底盘白名单内" % k)
            continue
        e = envelope.get(k)
        if isinstance(e, dict) and "min" in e and "max" in e:
            if not (e["min"] <= val <= e["max"]):
                reasons.append("ENV1 %s=%s 超出包络 [%s, %s]"
                               % (k, val, e["min"], e["max"]))

    # 底盘一致
    if v is not None and v.get("chassis_type") != chassis:
        reasons.append("K1 裁决底盘(%s)与指令底盘(%s)不一致"
                       % (v.get("chassis_type"), chassis))
    return (not reasons), reasons
