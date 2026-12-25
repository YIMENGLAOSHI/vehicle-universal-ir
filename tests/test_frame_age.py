#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""tests/test_frame_age.py — 快照时龄必须进物理量（缺陷修复的回归锁）。

背景：此前 AGE1 只是闸门——快照没超预算就当作零误差，于是 120 km/h 下一帧
149 ms 前的数据带来约 5 m 的位置偏差却完全不进余量计算，**系统性高估安全余量**。
修法是把时龄折进反应项：reaction = v·(t_react + age)。

这里断言的是量化关系，不只是"方向变了"：
余量减少量必须等于 v·Δage（舍入误差内）。
"""
import os
import sys
import unittest

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "kernel"))
sys.path.insert(0, os.path.join(ROOT, "tools"))

import profiles as PR                    # noqa: E402
from physics import KernelError, compute_verdict  # noqa: E402
from vehicle_check import Validator, load_schema, semantic  # noqa: E402

TS = 1_000_000
V120 = 120 / 3.6          # 33.333 m/s


def frame(speed_mps, dist, mu=0.85, ts=TS, budget=150):
    return {
        "frame_id": "urn:vehicle-ir:frame:gw:%d" % ts,
        "chassis_type": "ground_wheel",
        "timestamp_ms": ts,
        "age_budget_ms": budget,
        "speed_mps": round(speed_mps, 3),
        "accel_mps2": 0.0,
        "obstacle": {"present": True, "distance_m": dist, "closing_speed_mps": 0.0},
        "friction_mu": mu,
        "grade_deg": 0.0,
        "altitude_m": None,
        "sensor_health": {"vision_ok": True, "thermal_ok": True,
                          "radar_ok": True, "imu_ok": True},
    }


def verdict_at(age_ms, dist=60.0, speed=V120):
    f = frame(speed, dist, ts=TS)
    return compute_verdict(PR.PROFILES["car"], f, now_ms=TS + age_ms)


class TestAgeEntersPhysics(unittest.TestCase):

    def test_fresh_frame_unchanged(self):
        """age=0 必须与修复前完全一致（不改变新鲜帧的任何数字）。"""
        v = verdict_at(0)
        car = PR.PROFILES["car"]
        self.assertAlmostEqual(v["reaction_distance_m"], V120 * car["reaction_time_s"],
                               places=3)
        self.assertEqual(0, v["snapshot_age_ms"])
        self.assertEqual(0.0, v["age_distance_m"])

    def test_margin_strictly_worse_with_age(self):
        fresh, stale = verdict_at(0), verdict_at(140)
        self.assertLess(stale["margin_m"], fresh["margin_m"])
        self.assertGreater(stale["stopping_distance_m"], fresh["stopping_distance_m"])

    def test_margin_loss_equals_v_times_age(self):
        """量化关系：余量减少 = v·Δage。120km/h 下 150ms 就是 5.0 m。"""
        for age in (40, 80, 100, 140, 150):
            fresh, aged = verdict_at(0), verdict_at(age)
            drop = fresh["margin_m"] - aged["margin_m"]
            expect = V120 * age / 1000.0
            self.assertAlmostEqual(drop, expect, places=2,
                                   msg="age=%dms 余量减少 %.3f，应为 %.3f" % (age, drop, expect))

    def test_age_distance_field_is_consistent(self):
        v = verdict_at(120)
        self.assertAlmostEqual(v["age_distance_m"], V120 * 0.12, places=3)
        # 反应项拆得开：总反应距离 − 时龄距离 = 新鲜帧的反应距离（v·t_react）
        self.assertAlmostEqual(v["reaction_distance_m"] - v["age_distance_m"],
                               V120 * PR.PROFILES["car"]["reaction_time_s"], places=2)
        car = PR.PROFILES["car"]
        self.assertAlmostEqual(v["reaction_distance_m"],
                               V120 * (car["reaction_time_s"] + 0.12), places=3)
        self.assertAlmostEqual(v["reaction_time_used_s"], car["reaction_time_s"] + 0.12,
                               places=4)

    def test_severity_escalates_with_age(self):
        """同一场景新鲜时 ok，旧帧必须至少抬一级（150ms 只吃掉 5 m，别指望跨两级）。"""
        ladder = ["ok", "watch", "critical", "collision_imminent"]
        dist = 140.0
        fresh, aged = verdict_at(0, dist=dist), verdict_at(150, dist=dist)
        self.assertEqual("ok", fresh["severity"], "fresh margin=%s" % fresh["margin_m"])
        self.assertGreater(ladder.index(aged["severity"]), ladder.index(fresh["severity"]),
                           "age=150ms 后仍是 %s（margin %s→%s）" % (
                               aged["severity"], fresh["margin_m"], aged["margin_m"]))
        # 更旧（逼近预算上限）时不得回落
        ranks = [ladder.index(verdict_at(a, dist=dist)["severity"]) for a in (0, 50, 100, 150)]
        self.assertEqual(sorted(ranks), ranks, ranks)

    def test_monotone_across_ages(self):
        prev_margin, prev_stop = None, None
        for age in range(0, 151, 15):
            v = verdict_at(age)
            if prev_margin is not None:
                self.assertLessEqual(v["margin_m"], prev_margin, age)
                self.assertGreaterEqual(v["stopping_distance_m"], prev_stop, age)
            prev_margin, prev_stop = v["margin_m"], v["stopping_distance_m"]

    def test_boundary_age_equals_budget_accepted(self):
        v = verdict_at(150)
        self.assertEqual(150, v["snapshot_age_ms"])

    def test_over_budget_rejected(self):
        with self.assertRaises(KernelError) as cm:
            verdict_at(151)
        self.assertIn("AGE1", str(cm.exception))

    def test_negative_age_rejected(self):
        """时间戳超前=时钟不同步：必须拒裁，而且绝不能反向减小刹停距离。"""
        f = frame(V120, 60.0, ts=TS)
        with self.assertRaises(KernelError) as cm:
            compute_verdict(PR.PROFILES["car"], f, now_ms=TS - 50)
        self.assertIn("AGE2", str(cm.exception))

    def test_stale_verdict_still_schema_valid(self):
        v = verdict_at(149)
        errs = Validator().validate(v, load_schema("verdict")) + semantic("verdict", v)
        self.assertEqual([], errs, errs[:2])

    def test_marine_larger_budget_scales(self):
        """潜艇预算 300ms：慢速下误差小，但依然必须计入。"""
        f = frame(5.0, 40.0, mu=None, ts=TS, budget=300)
        f["chassis_type"] = "marine"
        f["depth_m"] = 60.0
        prof = dict(PR.PROFILES["submarine"])
        fresh = compute_verdict(prof, f, now_ms=TS)
        aged = compute_verdict(prof, f, now_ms=TS + 300)
        self.assertAlmostEqual(fresh["margin_m"] - aged["margin_m"], 5.0 * 0.3, places=3)


    def test_explain_mentions_staleness(self):
        """人话解释必须带出时龄与它贡献的米数。

        这条是补漏：`up`/`stale` 两个分支都只在特定条件下非空，
        此前没有任何测试覆盖它们，导致格式串少一个占位符的 TypeError
        只在 CLI 运行时才炸——而 CLI 当时恰好只跑了 age=0 的场景。
        """
        import json as _json
        import pipeline as P
        r = P.decide("car", {"speed_kmh": 120, "distance_m": 60, "friction_mu": 0.85,
                             "timestamp_ms": TS}, now_ms=TS + 149)
        self.assertIn("时龄贡献", r["explain"])
        self.assertIn("149", r["explain"])
        # age=0 时不该出现这句（不是无条件拼接）
        f = P.decide("car", {"speed_kmh": 120, "distance_m": 60, "friction_mu": 0.85,
                             "timestamp_ms": TS})
        self.assertNotIn("时龄贡献", f["explain"])
        # 仲裁升级分支（up 非空）也要能正常成句
        e = P.decide("car", {"speed_kmh": 120, "distance_m": 60, "friction_mu": 0.85,
                             "timestamp_ms": TS}, evade=True)
        self.assertIn("仲裁按规避能力升级为", e["explain"])
        _json.dumps(r["command"])   # 顺带确认可序列化


if __name__ == "__main__":
    unittest.main()
