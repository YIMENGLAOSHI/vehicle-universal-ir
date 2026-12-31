#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""pipeline.py — 一条端到端演示管道：实时数据进 → 裁决与指令出。

给谁用：投资人/评审只需要把某一类交通工具的实时读数（速度、距离、μ/深度/高度）
交给 `decide()`，就能拿到
  ① 归一 SensorFrame（内核唯一输入格式）
  ② 确定性物理裁决（刹车距离/余量/严重度）
  ③ 该底盘的执行指令（经白名单+包络+车道+出处四道纪律）
  ④ 线上字节 + 逐字节往返校验
  ⑤ 一段人话解释（不含任何术语黑箱）

链路顺序就是技术方案 §6.1 的顺序，任何一环被跳过都会在这里报错：
  输入适配器 → physics.compute_verdict → arbiter.build_command →
  arbiter.check_command → adapters_out 线格式 → 往返校验

诚实边界（勿删）：
  * 全部档案 sim_only=true，未上过真实硬件；
  * 线格式的 CAN ID / MAVLink 消息号 8100 为本仓自定义，未登记 DBC、未注册官方消息集；
  * 管道不做滤波/融合/定位，输入必须是已归一的实时读数。
"""
from __future__ import annotations

import json
import time

import adapters
import adapters_ext
import observation_mapper
import adapters_out
import arbiter
import physics
import profiles

INPUT = dict(adapters.INPUT_ADAPTERS)
INPUT.update(adapters_ext.INPUT_ADAPTERS_EXT)

# 本仓自定义 CAN 基础 ID（未登记 DBC，量产前须替换为主机厂分配值）
CAN_BASE = {"ground_wheel": 0x18FA0000, "marine": 0x18FB0000}
MAV_MSGID = 8100            # 自研消息，未在官方消息集注册

SEVERITY_PLAIN = {
    "ok": "安全，保持当前状态",
    "watch": "余量偏小，应先减速",
    "critical": "余量不足，必须全力减速",
    "collision_imminent": "按当前物理量已停不住，立即全力制动",
}


class PipelineError(Exception):
    """管道某一环失败；rule 字段给出可核对的规则号。"""

    def __init__(self, rule, msg):
        super().__init__("%s %s" % (rule, msg))
        self.rule = rule


# 适配器自带的 frame_id 前缀（与 adapters.py / adapters_ext.py 保持一致）
FRAME_PREFIX = {"ground_wheel": "gw", "rotorcraft": "rc",
                "fixed_wing": "fw", "marine": "sm"}


def to_frame(chassis, raw, age_budget_ms=None):
    if chassis not in INPUT:
        raise PipelineError("ADP0", "无该底盘输入适配器：%s（可选 %s）"
                            % (chassis, sorted(INPUT)))
    # 原始数据没带时间戳时按“现在”打点——演示场景真实时间即新鲜度
    raw = dict(raw)
    explicit_ts = raw.get("timestamp_ms") is not None
    raw.setdefault("timestamp_ms", int(time.time() * 1000))
    frame = INPUT[chassis](raw, age_budget_ms or 150)
    if explicit_ts:
        # 确定性 frame_id：适配器默认用 time.time() 生成，会让同一份输入
        # 两次跑出不同 verdict_id（verdict_id 哈希整个 frame）。演示与回执
        # 要求“同输入同 ID”，故显式给了时间戳时改用可复现 ID。
        frame["frame_id"] = "urn:vehicle-ir:frame:%s:%d" % (
            FRAME_PREFIX[chassis], int(raw["timestamp_ms"]))
    return frame


def wire_for(profile, cmd):
    """执行指令 -> 线上字节，并立刻解码回来做逐字节往返校验。

    往返不一致直接报错：线格式层不允许“大概一样”。
    """
    payload = cmd.get("payload") or {}
    if not payload:
        return {"format": "none", "note": "无执行字段（保持/建议车道），不下发线格式"}
    chassis = profile["chassis_type"]
    fmt = profiles.WIRE_BY_CHASSIS.get(chassis)
    if fmt == "can":
        base = CAN_BASE.get(chassis, 0x18FA0000)
        if chassis == "marine":
            data = adapters_out.pack_thrust(payload.get("reverse_thrust_pct", 0),
                                            payload.get("ballast_pct", 0),
                                            payload.get("pitch_deg", 0))
            back = adapters_out.unpack_thrust(data)
        else:
            data = adapters_out.pack_brake(payload.get("brake_pct", 0),
                                           payload.get("steer_deg", 0))
            back = adapters_out.unpack_brake(data)
        desc = adapters_out.encode_can(base | (0x01 if chassis != "marine" else 0x02), data)
        cid, again = adapters_out.decode_can(desc)
        if again != data:
            raise PipelineError("WIRE1", "CAN 往返字节不一致")
        return {"format": "can-fd", "descriptor": desc, "decoded_back": back,
                "roundtrip_ok": (again == data),
                "registered": "CAN ID 未登记 DBC（本仓自定义）"}
    if fmt == "mavlink":
        data = adapters_out.pack_attitude(payload.get("pitch_deg", 0),
                                          payload.get("climb_rate_mps", 0))
        frame = adapters_out.encode_mavlink(MAV_MSGID, data, seq=0, sysid=1, compid=1)
        mid, again = adapters_out.decode_mavlink(frame)
        if again != data or mid != MAV_MSGID:
            raise PipelineError("WIRE1", "MAVLink 往返不一致")
        return {"format": "mavlink-v2", "frame_hex": frame.hex(), "msgid": mid,
                "decoded_back": adapters_out.unpack_attitude(again),
                "roundtrip_ok": True,
                "registered": "msgid 8100 自研，未注册官方消息集"}
    return {"format": "none", "note": "底盘 %s 无线格式映射" % chassis}


def plain_text(profile, frame, verdict, cmd, wire, action_taken=None):
    """人话解释——投资人不需要读懂 JSON 也知道系统判了什么。"""
    v = verdict["speed_mps"]
    unit = "m/s"
    depth = frame.get("depth_m")
    alt = frame.get("altitude_m")
    where = ""
    if profile["chassis_type"] == "marine":
        where = "，当前深度 %.1f m" % depth if depth is not None else ""
    elif profile["chassis_type"] in ("rotorcraft", "fixed_wing"):
        where = "，当前高度 %.1f m" % alt if alt is not None else ""
    kph = "（%.0f km/h）" % (v * 3.6) if profile["chassis_type"] in (
        "ground_wheel", "marine") else ""
    mu = frame.get("friction_mu")
    surf = "，路面附着系数 μ=%.2f" % mu if mu is not None else "，无地面附着可用（μ=null）"

    ob = frame.get("obstacle") or {}
    if not ob.get("present"):
        head = "车速 %.1f %s%s%s。未检测到目标 → 判定 ok，保持当前状态。" % (
            v, unit, kph, where)
        return head + " 本条指令未携带执行字段。"
    dist = ob["distance_m"]
    stop = verdict["stopping_distance_m"]
    marg = verdict["margin_m"]
    act = cmd.get("payload") or {}
    act_s = "、".join("%s=%s" % (k, val) for k, val in sorted(act.items())) or "无执行字段"
    taken = action_taken or verdict["required_action_class"]
    up = ("（内核要求 %s，仲裁按规避能力升级为 %s）" % (
        verdict["required_action_class"], taken)
        if taken != verdict["required_action_class"] else "")
    age_ms = verdict.get("snapshot_age_ms", 0)
    age_m = verdict.get("age_distance_m", 0.0)
    stale = ("（快照已 %.0f ms，其中时龄贡献 %.2f m）" % (age_ms, age_m)
             if age_ms else "")
    return ("车速 %.1f %s%s%s%s。要停住需要 %.1f m（含反应 %.1f m%s），"
            "而目标只在 %.1f m 处 → 余量 %.1f m → 判定 %s：%s。"
            "下发指令 %s%s%s%s。") % (
        v, unit, kph, where, surf, stop, verdict["reaction_distance_m"], stale, dist, marg,
        verdict["severity"], SEVERITY_PLAIN[verdict["severity"]],
        taken, up, " → " if act else "", act_s)


def decide(profile_key, raw, lane="fast_override", evade=False,
           advisory_text=None, now_ms=None, age_budget_ms=None,
           profile_override=None):
    """实时原始读数 -> 全链路结果字典（纯确定性，无网络、无模型调用）。

    profile_override：仅用于演示"档案写错会怎样"（如 max_decel 超 1.4g），
    覆盖后 sim_only 仍强制为 true——不许用覆盖来假装上过真车。
    """
    profile = profiles.get(profile_key)
    if profile_override:
        profile = dict(profile)
        profile.update(profile_override)
        profile["sim_only"] = True
    chassis = profile["chassis_type"]
    frame = to_frame(chassis, raw, age_budget_ms)
    return _adjudicate(profile, frame, lane=lane, evade=evade,
                       advisory_text=advisory_text, now_ms=now_ms)


def _adjudicate(profile, frame, *, lane, evade, advisory_text, now_ms):
    """裁决链：physics -> 仲裁四道 -> 线格式 -> EV1。

    V3 拆分：本函数只关心「拿到帧之后怎么判」，帧由 decide() 的经典适配器
    或 decide_from_observation() 的严格映射层提供——两条输入路径共用同一
    物理裁决代码，映射层不得改写裁决逻辑。
    """
    chassis = profile["chassis_type"]
    verdict = physics.compute_verdict(profile, frame, now_ms=now_ms)
    cmd = arbiter.build_command(verdict, profile, lane=lane,
                                advisory_text=advisory_text, evade=evade)
    ok, reasons = arbiter.check_command(cmd, profile, {verdict["verdict_id"]: verdict})
    if not ok:
        raise PipelineError("ARB", "仲裁拒绝：" + "；".join(reasons))
    action_taken = arbiter.effective_action(verdict, profile, lane=lane, evade=evade)
    # EV1：回执说的必须等于车真做的。这条在仲裁之后、下发之前——
    # 因为"通过仲裁但记录与执行不一致"的指令同样不能进车（TRX 实测缺陷的封堵点）。
    ev1 = arbiter.receipt_action_consistency(cmd, profile, verdict)
    if ev1:
        raise PipelineError("EV1", "记录与执行不一致：" + "；".join(ev1))
    cap_ok, cap_why = arbiter.directional_capability(
        profile, verdict.get("speed_mps")) if lane != "slow_advice" else (True, [])
    wire = wire_for(profile, cmd)
    # 下发时刻盖章：反馈闭环要靠它判超时。取自本次裁决所用的 now
    # （now_ms 缺省则等于快照时间戳）——因此仍然确定性可复算，不引入 time.time()。
    issued_at_ms = int(now_ms if now_ms is not None else frame["timestamp_ms"])
    return {"profile_id": profile["profile_id"], "chassis_type": chassis,
            "lane": lane, "frame": frame, "verdict": verdict, "command": cmd,
            "action_taken": action_taken, "issued_at_ms": issued_at_ms,
            # 规避能力的诚实声明：想规避但做不到时必须留下原因，而不是静默变成 stop
            "evade_requested": bool(evade and lane != "slow_advice"),
            "evade_available": bool(cap_ok),
            "evade_blockers": list(cap_why),
            "wire": wire, "explain": plain_text(profile, frame, verdict, cmd,
                                                wire, action_taken),
            "guards": {"no_llm_in_fast_lane": bool(verdict["no_llm"]),
                       "sim_only_profile": bool(profile["sim_only"]),
                       "arbiter_passed": ok,
                       "roundtrip_verified": wire.get("roundtrip_ok", True)}}


def decide_from_observation(profile_key, observation, *, observation_inputs=None,
                            lane="fast_override", evade=False,
                            advisory_text=None, now_ms=None, age_budget_ms=None):
    """V3：observation-v0.3 → 严格映射（不编造缺失物理量）→ 同一物理裁决链。

    诚实边界：
    * 映射拒绝（MAP1..MAP9）一律转成 PipelineError("MAP", ...)——绝不回退到
      零填充帧或墙上时间戳（冻结适配器的已知缺陷，本路径不复现）。
    * 物理裁决独立性：本函数只决定「帧从哪来」；verdict 仍由
      physics.compute_verdict 确定性计算，映射层输出不得改写裁决逻辑。
    * observation_inputs 供调用方显式提供 mapper 需要的外部量
      （accel_mps2 / previous / obstacle / friction_mu / require_explicit_health）；
      缺什么就 MAP* 拒绝，本函数不代填任何物理量。
    * 只读边界不变：本路径不新增任何下发行为，wire 仍经既有白名单与往返校验。
    """
    profile = profiles.get(profile_key)
    chassis = profile["chassis_type"]
    now_ns = int(now_ms * 1_000_000) if now_ms is not None else time.time_ns()
    kw = dict(observation_inputs or {})
    kw["age_budget_ms"] = age_budget_ms or 150
    try:
        frame, mapping_receipt = observation_mapper.map_observation(
            observation, chassis_type=chassis, now_ns=now_ns, **kw)
    except observation_mapper.MappingRejected as e:
        raise PipelineError("MAP", "观测无法忠实映射：%s %s%s" % (
            e.code, e, ("；缺失=%s" % e.missing) if e.missing else ""))
    result = _adjudicate(profile, frame, lane=lane, evade=evade,
                         advisory_text=advisory_text, now_ms=now_ms)
    result["observation_mapping"] = {
        "mapping_version": mapping_receipt["mapping_version"],
        "source_hash": mapping_receipt["source_hash"],
        "externally_supplied": mapping_receipt["externally_supplied"],
        "not_mapped": mapping_receipt.get("not_mapped"),
    }
    return result


def decide_tolerant(profile_key, raw, **kw):
    """演示 CLI 用：把拒绝转成结构化输出，而不是让进程崩。"""
    try:
        return decide(profile_key, raw, **kw)
    except (PipelineError, physics.KernelError, arbiter.ArbiterError,
            ValueError, KeyError) as e:
        rule = getattr(e, "rule", "KERNEL")
        return {"rejected": True, "rule": rule, "reason": str(e),
                "profile_id": profile_key}


def as_json(obj):
    return json.dumps(obj, ensure_ascii=False, indent=1, sort_keys=False)
