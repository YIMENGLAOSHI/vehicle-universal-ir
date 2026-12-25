# -*- coding: utf-8 -*-
"""crane.py — 塔吊防摇机理内核（第二行业闭环，机理层）。

物理全部闭式、教科书级：
  1. 单摆周期  T = 2π·√(L/g)               （L=绳长）
  2. 稳态偏角  θ_ss = arctan(a_t/g)         （小车加速度恒定时载荷摆到的平衡角）
  3. ZV 输入整形（Singer & Seering 1990；Singhose 综述）：把一步加速度拆成
     相隔半个摆周期的两个半幅脉冲；零阻尼、模型准确时残摆严格为零。
  4. 模型频率误差 δ = ω/ω_n 下，ZV 残摆分量 V(δ) = |cos(πδ/2)|（零阻尼推导；
     忽略绳阻尼会高估残摆——对安全侧保守，可接受）。

判据语义（与主内核同构）：
  - 余量 = 边界距离 − 载荷水平摆幅（x = L·sin(θ)）；
  - 档位分数同 TIER_A_FRAC：decel=0.4（减小小车加速度）/stop=1.0（小车停）；
  - 输出同时给出 naive（不整形）与 shaped（ZV 整形）两套余量，
    差值就是"这套架构在这个工况下买回来的米数"。

诚实边界（FIXTURE_ONLY 纪律，与 rail.py 相同）：
  - 参数（绳长范围、小车加速能力、包络角）是**设定的档案值**，非实测；
  - 忽略绳阻尼、吊钩群多摆（double-pendulum）、风扰与结构柔度——
    前一项使残摆估计偏保守，后两项此处不建模、上真机前必须补；
  - 无训练环：本模块只有机理与负向对照，没有任何"从数据学来"的东西。
"""
from __future__ import annotations
import math

G = 9.81  # m/s²（标准重力；塔吊工作海拔差异 <0.3%，不影响判级）

# 档案（fixture 值，非实测；上真机前按实测重登）
CRANE_PROFILE = {
    "profile_id": "tower-crane-60m",
    "rope_len_bounds_m": [10.0, 80.0],
    "trolley_accel_max_mps2": 0.6,
    "sway_angle_limit_deg": 3.0,        # 包络角：载荷摆角超过即触碰包络判定
    "boundary_distance_default_m": 1.2, # 载荷与结构的最小允许水平间隙
    "data": "FIXTURE_ONLY",             # 参数为设定值，非实测——由测试钉住本声明
}

SEVERITY_LADDER = ("ok", "watch", "critical", "collision_imminent")  # 与主内核同词表


def sway_period_s(L, g=G):
    """单摆周期 T = 2π√(L/g)。"""
    return 2.0 * math.pi * math.sqrt(L / g)


def steady_deflection_rad(a_t, g=G):
    """恒定小车加速度下的稳态摆角 θ_ss = arctan(a_t/g)。"""
    return math.atan(a_t / g)


def residual_fraction(delta, g=G):
    """ZV 残摆分量（零阻尼）：V(δ) = |cos(πδ/2)|，δ=ω_actual/ω_nominal。

    δ=1（模型准确）→ 0；δ=0 时 V=1（整形完全失效，等同 naive）。
    """
    return abs(math.cos(math.pi * delta / 2.0))


def shape_zv(a_step, L, g=G):
    """把一步小车加速度 a_step 拆成 ZV 双脉冲。

    返回两个脉冲（各半幅，相隔半周期）。零阻尼、模型准时，
    残摆严格为零——这就是"可证伪的机理声明"，负向对照拆的就是它。
    """
    T = sway_period_s(L, g)
    half = a_step / 2.0
    return {
        "T_s": round(T, 4),
        "pulses": [
            {"t_s": 0.0, "a_mps2": half},
            {"t_s": round(T / 2.0, 4), "a_mps2": half},
        ],
    }


def _severity(margin, boundary):
    """与主内核同构的判级：余量相对边界的分数阈值。"""
    if margin < 0:
        return "collision_imminent"
    if margin < 0.15 * boundary:
        return "critical"
    if margin < 0.50 * boundary:
        return "watch"
    return "ok"


def adjudicate(frame, profile=CRANE_PROFILE):
    """frame（绳长/请求加速度/边界距离/模型频率比）→ 裁决（含 naive 与 shaped 对照）。

    frame 字段：
      rope_len_m          绳长（m，须在档案范围内）
      trolley_accel_mps2  请求的小车加速度（m/s²，>0；0=维持）
      boundary_distance_m 载荷-结构水平间隙（m，可选，默认档案值）
      freq_ratio          实际摆频/模型摆频 δ（可选，默认 1.0=模型准确）
    """
    L = float(frame["rope_len_m"])
    lo, hi = profile["rope_len_bounds_m"]
    if not (lo <= L <= hi):
        raise ValueError("CRA1 绳长 %.1f 超出档案范围 [%.1f, %.1f]" % (L, lo, hi))
    a_t = float(frame.get("trolley_accel_mps2", 0.0))
    a_max = float(profile["trolley_accel_max_mps2"])
    if a_t < 0 or a_t > a_max:
        raise ValueError("CRA2 小车加速度 %.2f 超出 [0, %.2f]" % (a_t, a_max))
    boundary = float(frame.get("boundary_distance_m",
                               profile["boundary_distance_default_m"]))
    delta = float(frame.get("freq_ratio", 1.0))
    if delta <= 0:
        raise ValueError("CRA3 频率比 δ=%.3f 非正" % delta)

    theta_ss = steady_deflection_rad(a_t)
    v_frac = residual_fraction(delta)
    # naive：加速结束后摆幅≈θ_ss（无整形，摆就在那）；shaped：残摆=θ_ss·V(δ)
    x_naive = L * math.sin(theta_ss)
    x_shaped = L * math.sin(theta_ss) * v_frac
    margin_naive = boundary - x_naive
    margin_shaped = boundary - x_shaped

    shaped_cmd = shape_zv(a_t, L) if a_t > 0 else None
    verdict = {
        "verdict_kind": "crane_sway",
        "profile_id": profile["profile_id"],
        "data": profile["data"],
        "period_s": round(sway_period_s(L), 4),
        "theta_ss_deg": round(math.degrees(theta_ss), 3),
        "residual_fraction": round(v_frac, 5),
        "excursion_naive_m": round(x_naive, 4),
        "excursion_shaped_m": round(x_shaped, 4),
        "margin_naive_m": round(margin_naive, 4),
        "margin_shaped_m": round(margin_shaped, 4),
        "severity": _severity(margin_shaped, boundary),
        "severity_naive": _severity(margin_naive, boundary),
        "required_action_class": "maintain" if a_t == 0 else (
            "stop" if _severity(margin_shaped, boundary) == "collision_imminent"
            else "decel"),
        "shaped_command": shaped_cmd,
        "gained_m": round(margin_shaped - margin_naive, 4),
        "computed_by": "deterministic_kernel",
        "no_llm": True,
    }
    return verdict
