#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""physics.py — 确定性快车道内核。

设计契约（用户需求的一句话翻译）：
  「前方有障碍物，不管什么交通工具都得停下」——这是**通用物理裁决**，
   只依赖速度、减速能力、反应时间与距离，与底盘种类无关；
  「汽车是轮子的操作，飞机是螺旋桨的操作」——这是**输出适配器**的事，
   内核不产生任何底盘特定字段。

解耦边界：
  输入层（各底盘适配器）→ 归一 SensorFrame → 本内核 → 通用 PhysicsVerdict
  → 仲裁器 → 输出适配器（按底盘生成 ActuationCommand）

诚实边界：
  a_max 取自 VehicleProfile 的**实测值**（该底盘在该工况下的制动/俯仰减速能力），
  内核不做"摩擦力公式套所有底盘"的越界通用化——轮式的 μ 适配由地面适配器
  换算进 max_decel 或由物理约束（PHYS1）核验；旋翼没有 μ，friction_mu=null。

延迟：纯算术，无模型调用、无 token。实测千次调用均值见 tests/test_kernel.py。
"""
from __future__ import annotations

import hashlib
import json
import math

G = 9.81
SEVERITY_LADDER = ("ok", "watch", "critical", "collision_imminent")
ACTION_BY_SEVERITY = {
    "ok": "maintain",
    "watch": "decel",
    "critical": "brake_max",
    "collision_imminent": "stop",     # 物理上停不下来时由仲裁转 evade（若底盘能力允许）
}


class KernelError(Exception):
    """输入违反物理/时龄约束，拒绝裁决（宁可不裁决，不可乱裁决）。"""


def _verdict_id(frame):
    h = hashlib.sha256(json.dumps(frame, sort_keys=True,
                                  ensure_ascii=False).encode("utf-8")).hexdigest()
    return "urn:vehicle-ir:verdict:" + h[:16]


def _gross_mass(profile, frame):
    """总质量 = 整备/载重 + 挂车。挂车质量来自**运行时状态**（司机挂了东西），
    不属于档案，所以读 frame；两处都没给就返回档案值（结果与旧版逐位一致）。
    """
    base = profile.get("mass_kg")
    trailer = frame.get("trailer_mass_kg")
    if base is None and trailer is None:
        return None, None
    total = float(base or 0.0) + float(trailer or 0.0)
    return (float(base or 0.0), float(trailer) if trailer is not None else None), total


def compute_verdict(profile, frame, now_ms=None):
    """VehicleProfile + SensorFrame -> PhysicsVerdict（纯函数，可逐位复现）。"""
    # --- 时龄守卫（AGE1/AGE2）---
    #   AGE1：超过预算的快照作废（原有语义）；
    #   AGE2：时间戳在未来（负时龄）说明时钟源不可信，同样拒裁。
    now = frame["timestamp_ms"] if now_ms is None else now_ms
    age = now - frame["timestamp_ms"]
    if age < 0:
        raise KernelError("AGE2 快照时间戳超前 %dms（时钟不同步），拒绝裁决" % (-age))
    if age > frame["age_budget_ms"]:
        raise KernelError("AGE1 快照时龄 %dms 超预算 %dms，拒绝裁决"
                          % (age, frame["age_budget_ms"]))

    # --- 底盘一致性（K1）：档案与快照必须同一底盘 ---
    if profile["chassis_type"] != frame["chassis_type"]:
        raise KernelError("K1 档案(%s)与快照(%s)底盘不一致"
                          % (profile["chassis_type"], frame["chassis_type"]))

    # --- 物理约束（PHYS1）：两段式语义 ---
    #   (a) 档案减速能力超出物理可能（> 1.4g，任何地面都不可能）→ 拒裁决（规格错误）；
    #   (b) 档案能力 > μ·g（湿地天天的情形）→ **钳制** effective a_max = μ·g，
    #       而不是拒绝 —— 雨天必须有裁决；拒裁决等于雨天无安全网。
    #     （demo_semantic.py 暴露了旧语义的缺陷：μ=0.49 时内核直接拒，无裁决可用。）
    a_max = float(profile["max_decel_mps2"])
    mu_sigma = None
    mu_eff = None
    mu_k = float(profile.get("mu_confidence_k", 2.0))
    mu_floored = False
    if profile["chassis_type"] == "ground_wheel":
        mu = frame.get("friction_mu")
        if mu is None:
            raise KernelError("PHYS2 轮式底盘缺 friction_mu，无法核验减速上限")
        if a_max > 1.4 * G:
            raise KernelError("PHYS1 规格错误：max_decel %.2f 超出物理可能（>1.4g）"
                              % a_max)
        # 不确定度进判据（回放结论）：μ 的乐观偏差靠修正表治，
        # 随机不确定度必须由**下分位**治——a ≤ μ·g 若用的是被高估的 μ 就钳不住。
        # μ_eff = μ_obs − k·σ（k 默认 2.0，可由档案覆盖）。σ 缺省 ⇒ 退化为原行为（向后兼容）。
        sigma = frame.get("friction_sigma")
        if sigma is not None:
            try:
                sigma = float(sigma)
            except (TypeError, ValueError):
                raise KernelError("PHYS3 friction_sigma 非数值（%r）" % (sigma,))
            if sigma != sigma or sigma in (float("inf"), float("-inf")):
                raise KernelError("PHYS3 friction_sigma 非有限（%r）" % sigma)
            if sigma < 0:
                raise KernelError("PHYS3 friction_sigma 为负（%s）" % sigma)
            if mu_k < 0:
                raise KernelError("PHYS4 mu_confidence_k 不得为负（%s）" % mu_k)
            mu_sigma = sigma
            mu_eff = float(mu) - mu_k * sigma
            if mu_eff <= 0.0:
                # 不确定度大到吃掉全部附着时，不给“无裁决”，而是给一个极保守的下界：
                # 拒裁决＝雨天无安全网（与 PHYS1 两段式同一立场）。
                mu_eff, mu_floored = 0.02, True
        else:
            mu_eff = float(mu)
        a_max = min(a_max, mu_eff * G)

    # --- 质量效应（MASS1）：制动受扭矩限制的那一段 ---
    # 物理口径必须说清楚，否则"加了质量模型"是假的：
    #   · 轮胎-路面附着极限 a = μ·g 与质量**无关**（上面已按 μ_eff 钳过）；
    #   · 但制动**扭矩/传动/结构**能提供的减速度与质量成反比 —— 重载车往往是这边先受限。
    # 所以需要档案登记"max_decel 是在多大质量下实测的"(brake_ref_mass_kg)。
    # 没登记就不假装算了：直接跳过，并在回执里标 mass_model=absent，
    # 免得挂个字段却让读者以为重载已经考虑进去了。
    mass_info, gross = _gross_mass(profile, frame)
    a_torque_limited = None
    ref_mass = profile.get("brake_ref_mass_kg")
    if gross and ref_mass and profile["chassis_type"] == "ground_wheel":
        a_spec = float(profile["max_decel_mps2"])
        a_torque_limited = a_spec * (float(ref_mass) / gross)
        if a_torque_limited < a_max:
            a_max = a_torque_limited

    # --- 坡度（GRADE1）：下坡直接吃掉制动能力 ---
    # 字段来源：`grade_deg` 是地面轮 frame 里**早就存在但一直没人消费**的量
    # （adapters 填 0.0，全仓零引用）。这与 mass_kg 一样属于"字段在那儿装作被用了"，
    # 本函数把它真正接上。
    # 符号约定（本仓定义，实车接入前必须按车辆自身的坡度符号复核，不得默认相同）：
    #   grade_deg > 0 表示**下坡**（对制动不利）；grade_pct 为可选替代（>0 同样按下坡），
    #   两者都缺省/为 0 时结果与加模型之前逐位相同。
    gp = frame.get("grade_pct")
    gd = frame.get("grade_deg")
    grade_deg = 0.0
    if gd not in (None, 0, 0.0):
        grade_deg = float(gd)
    elif gp not in (None, 0, 0.0):
        grade_deg = math.degrees(math.atan(float(gp) / 100.0))
    grade_term = 0.0
    grade_derated = False
    if grade_deg and profile["chassis_type"] == "ground_wheel":
        grade_term = G * math.sin(math.radians(grade_deg))
        a_max = a_max - grade_term
        if a_max <= 0.5:            # 下坡到几乎刹不住：不拒裁（拒裁＝无安全网），
            a_max, grade_derated = 0.5, True   # 而是钳到极保守下界并留痕

    v = float(frame["speed_mps"])
    # 反应项必须含**快照时龄**：AGE1 只负责“太旧就作废”，但没说过 149ms 的帧没有误差。
    # 一帧 age 毫秒前的位置，到裁决时已经偏移 v·age——120km/h 下 150ms 就是 5.0 m。
    # 此前该误差被完全忽略（余量按新鲜帧算），会系统性高估安全余量。
    t_r = float(profile["reaction_time_s"])
    age_s = age / 1000.0
    reaction = v * (t_r + age_s)
    age_distance = v * age_s
    stopping = (v * v) / (2.0 * a_max) + reaction

    ob = frame.get("obstacle") or {}
    distance = float(ob.get("distance_m", 0.0)) if ob.get("present") else None
    closing = float(ob.get("closing_speed_mps", 0.0)) if ob.get("present") else 0.0

    if distance is None:
        severity, action = "ok", "maintain"
        margin, ttc = 0.0, None
    else:
        margin = distance - stopping
        ttc = (distance / closing) if closing > 1e-9 else None
        if margin < 0:
            severity = "collision_imminent"
        elif margin < 0.15 * stopping:
            severity = "critical"
        elif margin < 0.5 * stopping:
            severity = "watch"
        else:
            severity = "ok"
        action = ACTION_BY_SEVERITY[severity]
        # TTC 更紧时升级（相对速度快的近目标）
        if ttc is not None and ttc < 2.0 and severity in ("watch", "critical"):
            severity = "collision_imminent"
            action = "stop"

    return {
        "verdict_id": _verdict_id(frame),
        "frame_ref": frame["frame_id"],
        "chassis_type": profile["chassis_type"],
        "speed_mps": v,
        "a_max_mps2": round(a_max, 4),
        # 质量/坡度留痕：没有这几项，"我们考虑了载重和坡道"就只是文档说法
        "gross_mass_kg": (round(gross, 1) if gross else None),
        "trailer_mass_kg": (mass_info[1] if mass_info else None),
        "mass_model": ("torque_scaled" if a_torque_limited is not None
                       else ("absent_no_ref_mass" if gross is not None else "not_applicable")),
        "grade_deg": round(grade_deg, 4),
        "grade_pct": (float(gp) if gp is not None else None),
        "grade_term_mps2": round(grade_term, 4),
        "grade_derated_floor": grade_derated,
        # 坡度符号是本仓约定、未经真车确认 —— 留痕，避免被当成已验证事实
        "grade_sign_convention": "positive=downhill(UNVERIFIED_ON_VEHICLE)",
        # μ 不确定度留痕：没有这三个字段，"我们考虑了不确定性"就只是口号
        "friction_sigma": mu_sigma,
        "mu_effective": (round(mu_eff, 5) if mu_eff is not None else None),
        "mu_confidence_k": (mu_k if mu_sigma is not None else None),
        "mu_margin_floored": mu_floored,
        "reaction_time_used_s": round(t_r + age_s, 4),
        "reaction_distance_m": round(reaction, 3),
        "snapshot_age_ms": int(age),
        "age_distance_m": round(age_distance, 3),
        "stopping_distance_m": round(stopping, 3),
        "margin_m": round(margin, 3),
        "severity": severity,
        "required_action_class": action,
        "computed_by": "deterministic_kernel",
        "no_llm": True,
    }


def severity_rank(severity):
    return SEVERITY_LADDER.index(severity)
