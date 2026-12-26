#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""receipt_integrity.py — 第 23 道门：回执与执行必须一致（EV1）。

为什么单独立一道门，而不是只留单元测试：
    2026-12-26 在 TRX 适配评审中实测到——档案有 `steer_deg` 字段但缺包络时，
    转角被填成 0、指令**照常通过全部既有检查**、回执却写着"紧急规避"。
    也就是当时 22 道门全绿，仍然放行了一个"记录了未发生的动作"的指令。
    这类错误的危险性不在于算错，而在于**让事后复盘相信一件没发生过的事**。

门本身必须自证有效，所以这里同时跑：
    1) 全部黄金向量的正向一致性；
    2) 三类植入缺陷（假 evade / 制动量不符 / 建议车道夹带执行字段）必须被抓到；
    3) 能力缺失时不得声称规避（TRX 低速转向锁的等价场景）。
任何一项没抓到，本门直接失败——否则它只是装饰。
"""
from __future__ import annotations
import copy
import json
import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "kernel"))

import arbiter            # noqa: E402
import physics            # noqa: E402
import pipeline           # noqa: E402
import profiles           # noqa: E402

VECTORS = os.path.join(ROOT, "conformance", "vectors.json")


def build_raw(prof_key, speed, distance, grade_deg=0.0, trailer=None):
    """按各底盘适配器的实际入参形态造原始读数（不猜字段名）。"""
    prof = profiles.get(prof_key)
    chassis = prof["chassis_type"]
    raw = {"speed_mps": speed, "distance_m": distance, "timestamp_ms": 1000}
    if chassis in ("ground_wheel",):
        raw["friction_mu"] = 0.85
        if grade_deg:
            raw["grade_deg"] = grade_deg
        if trailer:
            raw["trailer_mass_kg"] = trailer
    elif chassis in ("rotorcraft", "fixed_wing"):
        raw["altitude_m"] = 120.0
    elif chassis == "marine":
        raw["depth_m"] = 25.0
    return raw


def run_matrix():
    """端到端场景矩阵：每种底盘 × 速度 × 严重度倍数 × 车道 × 是否请求规避。

    注意：`conformance/vectors.json` 装的是 **schema 实例**（profile/frame/command 的
    合法/非法样例），不是可跑进管道的场景——本门第一版误把它当输入遍历，
    结果正向半边跑了 0 条却报"全部一致"，等于一道假门。改成显式矩阵后
    每格都真的跑出指令并核对回执。
    """
    bad, n = [], 0
    seen_sev = set()
    for prof_key in sorted(profiles.PROFILES):
        prof = profiles.get(prof_key)
        chassis = prof["chassis_type"]
        speeds = (2.0, 5.0, 12.0) if chassis == "marine" else (2.0, 11.1, 30.0)
        for speed in speeds:
            probe = build_raw(prof_key, speed, 1e6)
            f = pipeline.to_frame(chassis, dict(probe), 400)
            v0 = physics.compute_verdict(prof, f, now_ms=1000)
            sd = v0["stopping_distance_m"]
            # 倍数按严重度定义反推：margin=distance-stopping
            #   <0 → collision_imminent；<0.15·stopping → critical；
            #   <0.5·stopping → watch；否则 ok
            for mult, evade in ((0.6, False), (1.07, False), (1.2, False), (2.0, False),
                                (0.6, True), (1.07, True), (1.2, True)):
                raw = build_raw(prof_key, speed, round(sd * mult, 2),
                                grade_deg=(6.0 if mult == 0.6 else 0.0))
                for lane in ("fast_override", "slow_advice"):
                    n += 1
                    tag = "%s/sp%s/dm%.1f/%s/evade=%s/g=%s" % (
                        prof_key, speed, mult, lane, evade, raw.get("grade_deg", 0.0))
                    try:
                        r = pipeline.decide(prof_key, dict(raw), lane=lane, evade=evade,
                                            advisory_text="测试建议" if lane == "slow_advice" else None,
                                            now_ms=1000)
                    except pipeline.PipelineError as e:
                        if e.rule == "EV1":
                            bad.append("%s: 正常场景触发 EV1 -> %s" % (tag, e))
                        continue
                    except Exception as e:
                        bad.append("%s: 管道异常 %s" % (tag, str(e)[:70]))
                        continue
                    seen_sev.add(r["verdict"]["severity"])
                    issues = arbiter.receipt_action_consistency(r["command"], prof, r["verdict"])
                    if issues:
                        bad.append("%s: %s" % (tag, "；".join(issues)))
                    # 声称 evade 却没动方向机构，必须被抓
                    if r["action_taken"] == "evade":
                        want = arbiter.DIRECTIONAL_FIELDS.get(chassis, ())
                        if not any(r["command"]["payload"].get(f) for f in want):
                            bad.append("%s: 档位 evade 但方向执行量为 0" % tag)
    return n, bad, sorted(seen_sev)


def planted_defects_must_be_caught():
    """反向自证：把三类缺陷手动塞进去，门必须逐个抓到。"""
    raw = {"speed_kmh": 108, "distance_m": 30, "friction_mu": 0.85, "timestamp_ms": 1000}
    prof = profiles.get("car")
    r = pipeline.decide("car", dict(raw), lane="fast_override", now_ms=1000)
    v, cmd = r["verdict"], copy.deepcopy(r["command"])
    caught = []

    # 缺陷 1：声称规避，但转角为 0
    c1 = copy.deepcopy(cmd)
    c1["a_target_frac"] = 0.6
    c1["payload"] = {"brake_pct": 60.0, "steer_deg": 0}
    if any("EV1" in b for b in arbiter.receipt_action_consistency(c1, prof, v)):
        caught.append("假 evade（转角 0）")

    # 缺陷 2：档位说全力制动，实际只给一半
    c2 = copy.deepcopy(cmd)
    c2["payload"] = {"brake_pct": 50.0, "steer_deg": 0}
    if any("EV1 制动" in b for b in arbiter.receipt_action_consistency(c2, prof, v)):
        caught.append("制动量与档位不符")

    # 缺陷 3：建议车道夹带执行字段
    c3 = copy.deepcopy(cmd)
    c3["lane"] = "slow_advice"
    c3["payload"] = {"brake_pct": 100}
    if arbiter.receipt_action_consistency(c3, prof, v):
        caught.append("建议车道携带执行字段")

    # 缺陷 4：把包络抹掉后仍想标 evade —— 必须降级为 stop 而不是放行假记录
    stripped = copy.deepcopy(prof)
    stripped["actuators"]["envelope"].pop("steer_deg", None)
    vv = physics.compute_verdict(stripped, pipeline.to_frame("ground_wheel", dict(raw)),
                                 now_ms=1000)
    if arbiter.effective_action(vv, stripped, "fast_override", evade=True) != "evade":
        caught.append("缺包络时拒绝声称规避")

    expected = 4
    return expected, caught


def main():
    n, bad, seen = run_matrix()
    # 矩阵必须真覆盖到四档严重度，否则"全部一致"可能只是因为根本没跑出危险场景
    need = {"ok", "watch", "critical", "collision_imminent"}
    missing = need - set(seen)
    print("   端到端矩阵：%d 格，覆盖严重度 %s" % (n, seen))
    print("   正向一致性：%s" % ("全部通过" if not bad else "%d 项不一致" % len(bad)))
    for b in bad[:10]:
        print("      [X] %s" % b)
    if missing:
        print("      [X] 矩阵未覆盖严重度 %s —— 覆盖面不足，本门自证无效" % sorted(missing))
        return 1
    want, got = planted_defects_must_be_caught()
    print("   植入缺陷自证：%d/%d 被抓到 -> %s" % (len(got), want, "；".join(got) or "无"))
    missed = want - len(got)
    if bad or missed:
        print("   门失败：不一致 %d 项，漏抓植入缺陷 %d 项" % (len(bad), missed))
        return 1
    print("   门通过：回执与执行一致，且本门自证有效")
    return 0


if __name__ == "__main__":
    sys.exit(main())
