#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""semantic_bridge.py — 语义模型 → 纯算术内核 的**硬钳制**桥（纯 stdlib）。

反哺原则（这是本文件的全部内容，越界即拒）：
  1. 语义层只能修正**参数估计**（μ），永远不直接产生指令、不改变裁决规则；
  2. 修正幅度硬钳制 ±0.25（工件 bounds 声明）；
  3. PHYS1 不可逾越：修正后 a_max 仍受 μ·g 上限约束（与内核同一条物理律）；
  4. 工件完整性：self_sha256 校验失败 → 拒用语义修正，回退原始 μ 并标记；
  5. 修正来源必须标注 `inferred`——它不是观测，永远不该被当成观测。
"""
from __future__ import annotations

import hashlib
import json
import os

CORRECTION_ABS_MAX = 0.25
G = 9.81
ARTIFACT = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
                        "training", "artifacts", "semantic_mu_table.json")


def load_artifact(path=ARTIFACT):
    """加载并校验工件完整性。失败返回 (None, 原因)。"""
    try:
        art = json.load(open(path, encoding="utf-8"))
    except Exception as e:
        return None, "artifact 不可读: %s" % e
    claimed = art.get("self_sha256")
    if not claimed:
        return None, "artifact 缺 self_sha256"
    body = {k: v for k, v in art.items() if k != "self_sha256"}
    blob = json.dumps(body, ensure_ascii=False, indent=1, sort_keys=True)
    actual = hashlib.sha256(blob.encode("utf-8")).hexdigest()
    if actual != claimed:
        return None, "artifact 完整性校验失败（哈希不符，可能被篡改）"
    if art.get("bounds", {}).get("correction_abs_max") != CORRECTION_ABS_MAX:
        return None, "工件钳制声明与桥不一致"
    return art, None


def regime_of(frame_key_regimes):
    return frame_key_regimes


def correct_mu(mu_obs, features, artifact):
    """mu_obs + 蒸馏表修正，双钳制。返回 (mu_used, info)。

    分布外输入一律保守：桶缺失/未知枚举/缺失字段/非有限或负速度
    都只回退成「不修正」，绝不带着可疑输入去查表。
    """
    table = artifact["table"]
    speed = _finite_or_none(features.get("speed_mps"))
    if speed is None or speed < 0.0:
        return mu_obs, {"source": "raw", "clamped": False, "rejected_input": True,
                        "why": "速度非法/非有限 → 保守不修正"}
    reg = features.get("regime")
    if not isinstance(reg, str) or not reg:
        return mu_obs, {"source": "raw", "clamped": False, "rejected_input": True,
                        "why": "regime 缺失或类型非法 → 保守不修正"}
    bi = _bucket(speed, artifact["speed_buckets"])
    corr = table.get("%s|b%d" % (reg, bi))
    if corr is None:
        return mu_obs, {"source": "raw", "clamped": False,
                        "why": "桶缺失 → 保守回退（不修正）"}
    corr_raw = float(corr)
    corr = max(-CORRECTION_ABS_MAX, min(CORRECTION_ABS_MAX, corr_raw))
    corr_clamped = abs(corr - corr_raw) > 1e-12
    mu_obs_f = _finite_or_none(mu_obs)
    if mu_obs_f is None:
        raise BridgeInputError("μ 观测值非有限数值（%r）" % (mu_obs,))
    mu_used = mu_obs_f + corr
    clamped = False
    # 下界不得凭空造附着力：观测 μ 本身很小/为零时，修正结果也不得超过观测 μ
    floor = min(0.05, mu_obs_f)
    if mu_used < floor:
        mu_used, clamped = floor, True
    if mu_used > 1.5:
        mu_used, clamped = 1.5, True
    return round(mu_used, 4), {
        "source": "semantic(inferred)", "clamped": clamped,
        "correction_clamped": corr_clamped,
        "correction": corr, "bucket": "%s|b%d" % (reg, bi)}


def _bucket(speed, buckets):
    for i, (lo, hi) in enumerate(buckets):
        if lo <= speed < hi:
            return i
    return len(buckets) - 1


class BridgeInputError(ValueError):
    """物理输入本身不可信——上游必须拒绝裁决，而不是拿一个看起来合理的数继续算。

    存在理由（评审发现）：原实现对 μ≤0 会「地板到 0.05」，等于凭空造出
    0.49 m/s² 的附着力；NaN/inf/负速度也会被静默分桶。文档 §4.2 要求
    分布外输入必须显式降级——既不抛未捕获异常，也不伪造能力。
    """


def _finite_or_none(x):
    """把 NaN/±inf/非数值统一收敛成 None（不引 math，保持零依赖面最小）。"""
    try:
        f = float(x)
    except (TypeError, ValueError):
        return None
    if f != f or f == float("inf") or f == float("-inf"):
        return None
    return f


def corrected_a_max(profile, frame, artifact):
    """语义修正后的 a_max —— 但 PHYS1 与档案值两条硬线不动。

    返回 (a_max, info)。语义只允许把 μ 估计拉回正轨；
    a_max 仍取 min(档案实测, μ_used·g)（轮式）。
    """
    mu_raw = frame.get("friction_mu")
    if mu_raw is None:
        raise BridgeInputError("semantic_bridge 仅适用于轮式（有 μ）场景")
    mu_f = _finite_or_none(mu_raw)
    if mu_f is None:
        raise BridgeInputError("μ 非法（非数值或 NaN/inf）：%r" % (mu_raw,))
    if mu_f < 0.0:
        raise BridgeInputError("μ 为负（%s）：传感器或标定坏了，拒绝给出 a_max" % mu_f)
    if mu_f > 1.4:
        # 与内核 PHYS1 同一口径：>1.4g 属档案规格错误，不在这里悄悄钳成可用值
        raise BridgeInputError("μ=%.3f 超物理可能（>1.4g），规格错误" % mu_f)
    if "speed_mps" not in frame:
        raise BridgeInputError("缺 speed_mps，无法定位速度桶")
    feats = {"speed_mps": frame["speed_mps"]}
    # regime 由温度+观测 μ 推断（特征在 data_gen 中为 one-hot，桥内用最近桶）
    reg = _infer_regime(mu_f, frame.get("sensor_temp_c"))
    feats["regime"] = reg
    mu_used, info = correct_mu(mu_f, feats, artifact)
    a_raw = float(profile["max_decel_mps2"])
    ceiling = mu_used * G
    a_max = round(min(a_raw, ceiling), 4)
    info.update({"mu_used": mu_used,
                 "a_max": a_max,
                 "phys1_ceiling": round(ceiling, 4),
                 "clamped_by_phys1": a_raw > ceiling})
    return a_max, info


def _infer_regime(mu_obs, temp_c):
    """无 one-hot 时按观测 μ 与温度的最保守 regime 推断。"""
    if temp_c is not None and temp_c < 0:
        return "snow"
    if mu_obs > 0.7:
        return "dry"
    if mu_obs > 0.42:
        return "wet" if temp_c is None or temp_c > 5 else "snow"
    return "muddy"
