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


# 反查表：从已下发的分数还原动作档（EV1 用，不新增契约字段）。
# 1.0 同时是 brake_max 与 stop —— 二者执行量相同，此处取其一即可，
# 真正区分"停住还是全力制动"由裁决的 required_action_class 负责。
FRAC_TO_TIER = {0.0: "maintain", 0.4: "decel", 0.6: "evade", 1.0: "brake_max"}


G_MPS_PER_MPH = 0.44704      # 只有换算常数，不含任何车辆数值


class ArbiterError(Exception):
    """指令越权/越界/出处不明，拒绝下发。"""


# 各底盘"构成一次方向性规避"的执行机构（不同载具含义完全不同）：
#   轮式=方向盘；固定翼/旋翼=俯仰与爬升率；潜器=压载与俯仰。
# 没有这张表，能力检查就会把飞机/船的规避误判成"不能规避"（我第一版就犯了这个错，
# 被 test_airborne_verdict_low_decel 当场抓出）。
DIRECTIONAL_FIELDS = {
    "ground_wheel": ("steer_deg",),
    "rotorcraft": ("pitch_deg", "climb_rate_mps"),
    "fixed_wing": ("pitch_deg", "climb_rate_mps"),
    "marine": ("ballast_pct", "pitch_deg"),
}


def directional_capability(profile, speed_mps=None):
    """该底盘此刻到底能不能执行方向性规避。返回 (可用?, 原因列表)。

    修掉的缺陷（2026-12-26 实测，TRX 场景直接命中）：
    旧实现只看 `lane/evade/severity` 三个条件就允许 stop→evade，于是
      · 档案没有对应包络时转角被填成 0，指令**照常放行**，回执却写"已紧急规避"
        —— 一个没发生的动作被记录成躲过了；
      · 真实车辆（Ram 1500）的转向控制模块在低速段**硬件拒绝**执行转向，
        系统更不该声称"已规避"。
    原则：**回执说的必须等于车真做的**；做不到就不标 evade，宁可标 stop。

    不猜数值：档案没登记 `steer_min_speed_mps` 时只校验"有没有这个机构"，
    不校验"当前速度段能不能用"，并显式留 UNKNOWN，避免我们替真车编阈值。
    """
    reasons = []
    chassis = profile.get("chassis_type")
    want = DIRECTIONAL_FIELDS.get(chassis)
    if want is None:
        return False, ["CAP0 底盘 %r 未登记方向执行机构，不得声称已规避" % chassis]
    fields = set((profile.get("actuators") or {}).get("fields") or [])
    env = (profile.get("actuators") or {}).get("envelope") or {}
    usable = []
    for f in want:
        if f not in fields:
            continue
        e = env.get(f)
        if not isinstance(e, dict) or "min" not in e or "max" not in e:
            reasons.append("CAP1 %s 缺包络：能力未知，不能据此声称已执行" % f)
            continue
        if e.get("max", 0) == e.get("min", 0) == 0:
            reasons.append("CAP1 %s 包络为 0，不可执行" % f)
            continue
        usable.append(f)
    if not usable:
        return False, reasons or ["CAP1 无任何可用方向执行机构"]
    if chassis == "ground_wheel":
        v_min = profile.get("steer_min_speed_mps")
        if v_min is None:
            reasons.append("CAP1-U 未登记低速转向可用阈值（UNKNOWN）：只校验机构存在，"
                           "不校验速度段")
        elif speed_mps is None:
            reasons.append("CAP1-U 无车速，无法判定是否越过转向可用阈值")
        elif float(speed_mps) < float(v_min):
            return False, ["CAP2 车速 %.2f m/s 低于转向可用阈值 %.2f m/s，横向不可执行"
                           % (float(speed_mps), float(v_min))]
    return True, reasons


# 兼容旧调用名
lateral_capability = directional_capability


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
    升级前必须过 lateral_capability——不能声称做了车做不到的动作。
    """
    action = verdict["required_action_class"]
    if (action == "stop" and lane != "slow_advice" and evade
            and verdict["severity"] == "collision_imminent"):
        ok, _why = lateral_capability(profile, verdict.get("speed_mps"))
        if ok:
            return "evade"
        return "stop"          # 做不到的事不写进回执
    return action


def receipt_action_consistency(cmd, profile, verdict):
    """EV1：已下发指令必须自洽——动作档、执行量、能力三者互相对得上。

    抓的是这类错误：标着 evade 但转角为 0、档位分数与实际制动不符。
    **"记录与行为不一致"比"记录缺失"更危险**：它让事后复盘相信一个没发生过的动作。

    刻意只读**已下发的字段**（从 a_target_frac 反推动作档），不新增契约字段——
    加字段会牵动 schema 与黄金向量，而这条检查的价值不该以破坏既有可复算性为代价。
    """
    bad = []
    if cmd["lane"] == "slow_advice":
        if cmd.get("payload"):
            bad.append("SLOW1 建议车道携带执行字段")
        return bad
    frac = cmd.get("a_target_frac")
    tier = FRAC_TO_TIER.get(round(float(frac), 4) if frac is not None else None)
    if tier is None:
        bad.append("EV1 a_target_frac=%r 不在档位表内" % (frac,))
        return bad
    payload = cmd.get("payload") or {}
    env = (profile.get("actuators") or {}).get("envelope") or {}

    # 声称规避就必须真的动了方向机构（按底盘查，轮式看转角、飞行器看俯仰/爬升）
    if tier == "evade":
        want = DIRECTIONAL_FIELDS.get(profile.get("chassis_type"), ())
        moved = [f for f in want if payload.get(f)]
        if not moved:
            bad.append("EV1 档位为 evade 但方向执行量全为 0/缺失：%s —— 回执记录了未发生的规避动作"
                       % (list(want) or "无方向机构定义"))
    # 档位分数与实际制动量一致
    if "brake_pct" in payload and isinstance(env.get("brake_pct"), dict) \
            and "max" in env["brake_pct"]:
        want = round(frac * env["brake_pct"]["max"], 1)
        if abs(payload["brake_pct"] - want) > 0.11:
            bad.append("EV1 制动 %s%% 与档位 %s 应得 %s%% 不符"
                       % (payload["brake_pct"], tier, want))
    # 内核要求的动作级不得被悄悄放宽（可以更保守，不可以更激进）。
    # 例外：evade 是"用横向换纵向"的复合动作，其制动分量本来就低于 stop——
    # 拿纵向分数比它等于要求规避必须比刹停更狠，那是错的（被测试当场抓出）。
    # 因此 evade 的充分性由上面"必须有真实横向执行量"那条保证，此处只比较纯纵向档。
    if tier != "evade":
        want_action = verdict["required_action_class"]
        if want_action != "evade" and TIER_A_FRAC.get(tier, 0.0) < \
                TIER_A_FRAC.get(want_action, 0.0) - 1e-9:
            bad.append("EV1 执行档 %s(%s) 比裁决要求 %s(%s) 更激进不足——不得把请求变松"
                       % (tier, TIER_A_FRAC.get(tier), want_action,
                          TIER_A_FRAC.get(want_action)))
    return bad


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
