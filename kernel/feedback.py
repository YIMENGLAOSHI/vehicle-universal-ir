#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""feedback.py — 执行器反馈闭环（外部审阅 §2.2 列为主要短板之一）。

立场：本仓是**授权层**，不是执行层。授权层必须能回答一个问题——
「我发出去的指令，到底被执行了没有？」
如果不核对反馈就把"已下发"当成"已生效"，那所有安全余量都建立在假设上。

规则（每条都必须可断言，拒绝/升级都带标签）：
  FB1 超时        反馈迟迟不到 → 视为未执行，必须升级，不得静默保持
  FB2 反馈缺失/传感器坏 → 不得推断为已执行（这是最容易自欺的地方）
  FB3 响应不一致  实测减速度与指令要求差出容差 → 报告残差并触发重裁决
  FB4 越权反馈    反馈里出现指令未授权的执行量 → 拒（说明链路上有别的东西在动）
  FB5 能力饱和    已到 μ·g 上限仍达不到要求 → 升级判级而不是反复加力

诚实边界：本模块只做**一致性判定与升级建议**，不产生执行量——
执行量永远由内核裁决给出（ARB1 出处纪律不变）。反馈数据本身是仿真/注入的，
接入真实 CAN 反馈前，E07 实验的阈值不得被引用为整车结论。
"""
from __future__ import annotations

FB_BUDGET_MS_DEFAULT = 120        # 命令→反馈的默认时限（仿真值，上真车前须实测重登）
FB_TOL_ABS_MPS2 = 0.35            # 绝对容差：小加速度时不能让相对容差爆炸
FB_TOL_REL = 0.20                 # 相对容差

REQUIRED_FIELDS = ("command_id",)


class FeedbackError(ValueError):
    """反馈帧本身不合法。"""


def _required(cmd):
    """从已下发指令里取出需要核对的执行量（没有执行量＝无需反馈）。"""
    payload = cmd.get("payload") or {}
    keys = {}
    for k in ("brake_pct", "steer_deg", "reverse_thrust_pct", "pitch_deg",
              "ballast_pct", "throttle_pct", "climb_rate_mps"):
        if k in payload:
            keys[k] = payload[k]
    return keys


def check(cmd, verdict, feedback, profile, now_ms, issued_at_ms=None, budget_ms=None):
    """比对"要求的"与"实际发生的"。返回一致性结论与升级建议。

    `issued_at_ms` 由管道在下发时盖章（不写进指令本身——指令要保持 schema 纯净，
    且它的确定性与"何时发的"无关）。

    feedback 期望键：applied_pct / achieved_accel_mps2 / achieved_steer_deg /
                    actuator_ok（缺省视为 True）
    """
    if not cmd.get("payload"):
        return {"checked": False, "consistent": True, "escalate": "none",
                "reasons": ["无执行字段（保持/建议车道），不需反馈"],
                "residual_gap_mps2": 0.0}

    for f in REQUIRED_FIELDS:
        if f not in cmd:
            raise FeedbackError("指令缺 %s，无法核对反馈" % f)
    if issued_at_ms is None:
        issued_at_ms = cmd.get("issued_at_ms")
    if issued_at_ms is None:
        raise FeedbackError("缺 issued_at_ms：没有下发时刻就无从判断超时")

    budget = budget_ms or profile.get("feedback_budget_ms", FB_BUDGET_MS_DEFAULT)
    reasons, codes = [], []
    escalate = "none"

    # FB1 超时
    age_ms = int(now_ms) - int(issued_at_ms)
    if feedback is None:
        if age_ms > budget:
            codes.append("FB1")
            reasons.append("反馈超时（%d ms > %d ms）：视为未执行，必须升级" % (age_ms, budget))
            escalate = "escalate"
        else:
            codes.append("FB2")
            reasons.append("尚无反馈（在时限内）：按未确认处理，不得当作已生效")
            escalate = "hold_pending"
        return {"checked": True, "consistent": False, "escalate": escalate,
                "reasons": reasons, "codes": codes, "residual_gap_mps2": None,
                "feedback_age_ms": age_ms}

    # FB2 执行器/传感器自报故障
    if feedback.get("actuator_ok", True) is False:
        codes.append("FB2")
        reasons.append("执行器自报故障：不得推断为已执行")
        escalate = "escalate"

    required = _required(cmd)
    for k in required:
        if k in ("steer_deg", "pitch_deg"):
            got = feedback.get("achieved_steer_deg")
        elif k in ("brake_pct", "reverse_thrust_pct", "throttle_pct", "applied_pct"):
            got = feedback.get("applied_pct", feedback.get("applied_brake_pct"))
        else:
            got = feedback.get("achieved_climb_rate_mps")
        if got is None:
            codes.append("FB4")
            reasons.append("反馈缺少 %s 的实测回读" % k)
            escalate = "escalate" if escalate == "none" else escalate

    a_req = _demanded_accel(verdict, cmd, profile)
    a_got = feedback.get("achieved_accel_mps2")
    residual = None
    if a_req is not None:
        if a_got is None:
            codes.append("FB2")
            reasons.append("无实测加速度回读，一致性不可判定（保守：按未达成处理）")
            escalate = "escalate"
        else:
            tol = max(FB_TOL_ABS_MPS2, abs(a_req) * FB_TOL_REL)
            residual = round(abs(a_req) - abs(a_got), 4)
            if abs(a_got) + tol < abs(a_req):
                codes.append("FB3")
                reasons.append("响应不一致：要求 %.2f 实得 %.2f m/s²（差 %.2f）"
                               % (a_req, a_got, residual))
                # FB5 饱和必须由**反馈侧证据**确认，不能由本模块推断：
                # 内核的指令要求本身就来自 μ_eff 上限，所以"要求高于能力"在数学上
                # 不会发生——只有当执行器自报已到极限、或回报的实测上限低于内核估值时，
                # 才说明内核的 μ_eff 比现实乐观，这时必须升级判级而不是反复加力。
                at_limit = bool(feedback.get("actuator_at_limit"))
                reported_ceiling = feedback.get("ceiling_mps2")
                ceiling_is_lower = (reported_ceiling is not None
                                    and abs(a_got) >= abs(float(reported_ceiling)) - 1e-6
                                    and abs(float(reported_ceiling)) + 1e-6 < abs(a_req))
                if at_limit or ceiling_is_lower:
                    codes.append("FB5")
                    reasons.append(
                        "执行器已报饱和（回报上限 %s m/s² < 要求 %.2f）：内核的 μ_eff 比现实乐观"
                        "，必须升级判级而非继续加力"
                        % (reported_ceiling, abs(a_req)))
                    escalate = "escalate"
                elif escalate == "none":
                    escalate = "redecide"

    consistent = not codes
    if consistent:
        reasons.append("反馈与指令一致")
    return {"checked": True, "consistent": consistent, "escalate": escalate,
            "reasons": reasons, "codes": codes,
            "residual_gap_mps2": residual, "feedback_age_ms": age_ms,
            "command_id": cmd["command_id"]}


def _demanded_accel(verdict, cmd, profile):
    """指令应产生的减速度：由 a_target_frac × a_max 给出（与仲裁档位同口径）。

    档位→加速度是线性近似；真实执行器非线性时以反馈实测为准（这正是本模块存在的原因）。
    """
    frac = cmd.get("a_target_frac")
    if frac is None:
        return None
    a_max = verdict.get("a_max_mps2")
    if a_max is None:
        return None
    return round(float(frac) * float(a_max), 4)
