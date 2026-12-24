#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""seam.py — 接缝审计的载具迁移（泛化自 YIMENGLAOSHI/seam-audit 的乐谱气口判定）。

语义保持与上游 seam-audit 一致（Params 默认值逐字对齐）：
  静默 ≥ gap_min 个单位后才算一次「进入」；进入处若跳变 > jump_max 且
  claim_window 内无显式认领，记一次「重启」；重启率 > max_restart 即判接缝。

载具语境的两种轨道：
  * frame  轨道（entry_on_adjacent=False）：帧流按名义周期推进；
    gap = 连续丢帧数；jump = 相邻有效帧之间的速度跳变（相对量纲 scale）；
    认领 = 该处携带显式模式声明（如 MRM/降级标记）——
    「换了生成调用/换了传感器源」只是跨块，不算认领（上游纪律原样保留）。
  * mode   轨道（entry_on_adjacent=True）：手动→自动→降级→急停的每次切换即进入点
    （文本段落无静默的对应物）；jump = 优先级差；认领 = 显式的状态迁移声明。

诚实边界：本模块审计的是**数据流与状态流的一致性**，不是功能安全认证。
"""
from __future__ import annotations

GAP_MIN = 4
JUMP_MAX = 0.60
MAX_RESTART = 0.45
CLAIM_WINDOW = 2
# 上游出处：YIMENGLAOSHI/seam-audit seam_audit/judge.py 的 Params 默认值
# （gap_min=4 / jump_max=0.60 / max_restart=0.45 / claim_window=2）。


def judge(samples, entry_on_adjacent=False, gap_min=GAP_MIN,
          jump_max=JUMP_MAX, max_restart=MAX_RESTART,
          claim_window=CLAIM_WINDOW, scale=1.0):
    """samples: [{unit:int, value:float, claim:bool, block?:str}] -> 判定 dict。

    与上游一致：进入 = 有静默（或相邻即进入模式）；重启 = 跳变超阈 且 claim_window 内无认领。
    """
    smp = sorted(samples, key=lambda s: s["unit"])
    if len(smp) < 2:
        return {"entries": 0, "restarts": 0, "restart_rate": 0.0,
                "seam": False, "entries_detail": []}
    entries = restarts = 0
    detail = []
    for prev, nxt in zip(smp, smp[1:]):
        gap = nxt["unit"] - prev["unit"] - 1
        if not (entry_on_adjacent or gap >= gap_min):
            continue
        entries += 1
        jump = abs(float(nxt["value"]) - float(prev["value"])) / float(scale)
        claim = bool(prev.get("claim") or nxt.get("claim"))
        if not claim and claim_window > 0:
            # claim_window 内任一样本带认领即可（与上游语义一致）
            lo = prev["unit"]
            hi = nxt["unit"] + claim_window
            claim = any(s.get("claim") and lo <= s["unit"] <= hi
                        for s in smp if s is not prev and s is not nxt)
        restart = bool(jump > jump_max and not claim)
        restarts += int(restart)
        detail.append({"gap": gap, "jump": round(jump, 4),
                       "claim": claim, "restart": restart})
    rate = restarts / entries if entries else 0.0
    return {"entries": entries, "restarts": restarts,
            "restart_rate": round(rate, 4), "seam": rate > max_restart,
            "entries_detail": detail}


def audit_frame_stream(frames, nominal_period_ms=50, speed_scale_mps=25.0,
                       params=None):
    """传感器帧流轨道：丢帧即静默，速度突变需显式声明（MRM/降级标记）。"""
    p = params or {}
    samples = [{"unit": int(f["unit"]), "value": float(f["value"]),
                "claim": bool(f.get("claim")),
                "block": f.get("source", "s0")} for f in frames]
    return judge(samples,
                 entry_on_adjacent=False,
                 gap_min=int(p.get("gap_min", GAP_MIN)),
                 jump_max=float(p.get("jump_max", JUMP_MAX)),
                 max_restart=float(p.get("max_restart", MAX_RESTART)),
                 claim_window=int(p.get("claim_window", CLAIM_WINDOW)),
                 scale=float(speed_scale_mps))


def audit_mode_switch(transitions):
    """模式切换轨道：相邻切换即进入（entry_on_adjacent=True），认领=显式迁移声明。"""
    samples = [{"unit": int(t["unit"]), "value": float(t["priority_delta"]),
                "claim": bool(t.get("declared"))} for t in transitions]
    return judge(samples, entry_on_adjacent=True)


if __name__ == "__main__":
    # 演示：8 帧丢包 + 无认领的速度跳变 => 接缝判定成立（exit 1）
    frames = [{"unit": i, "value": 20.0 + i * 0.1} for i in range(10)]
    # 丢包后恢复的第一帧即跳变（20.9 -> 45.0，无认领）——跳变必须落在缺口处
    frames.append({"unit": 20, "value": 45.0})
    r = audit_frame_stream(frames)
    print("   帧流审计:", {k: r[k] for k in ("entries", "restarts",
                                            "restart_rate", "seam")})
    raise SystemExit(1 if r["seam"] else 2)
