#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""tests/test_semantic_bridge.py — 语义反哺桥（纯 stdlib 消费蒸馏表）。"""
import copy
import json
import os
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "kernel"))

from semantic_bridge import (ARTIFACT, correct_mu, corrected_a_max,  # noqa: E402
                             load_artifact)

TRUCK = {"profile_id": "truck", "chassis_type": "ground_wheel", "mass_kg": 12000,
         "max_speed_mps": 33.0, "max_decel_mps2": 5.0, "reaction_time_s": 0.5,
         "actuators": {"fields": ["brake_pct", "steer_deg"],
                       "envelope": {"brake_pct": {"min": 0, "max": 100},
                                    "steer_deg": {"min": -25, "max": 25}}},
         "sim_only": True}


def frame(mu_obs, speed=25.0, temp=None):
    return {"frame_id": "f1", "chassis_type": "ground_wheel",
            "timestamp_ms": 1000, "age_budget_ms": 150,
            "speed_mps": speed, "accel_mps2": 0.0,
            "obstacle": {"present": True, "distance_m": 55.0,
                         "closing_speed_mps": speed},
            "friction_mu": mu_obs, "grade_deg": 0.0, "altitude_m": None,
            "sensor_temp_c": temp,
            "sensor_health": {"vision_ok": True, "thermal_ok": True,
                              "radar_ok": True, "imu_ok": True}}


class TestArtifactIntegrity(unittest.TestCase):

    def test_loads_and_hash_ok(self):
        art, why = load_artifact()
        self.assertIsNone(why, why)
        self.assertIn("table", art)

    def test_tampered_artifact_refused(self):
        art = json.load(open(ARTIFACT, encoding="utf-8"))
        art["table"]["wet|b2"] = 0.9            # 有人想把湿地修正改成大幅加 μ
        tmp = ARTIFACT + ".tamper.json"
        json.dump(art, open(tmp, "w", encoding="utf-8"), ensure_ascii=False,
                  indent=1, sort_keys=True)
        try:
            got, why = load_artifact(tmp)
            self.assertIsNone(got, "篡改工件必须被拒")
            self.assertIn("完整性", why)
        finally:
            os.remove(tmp)


class TestCorrectionSemantics(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        cls.art, why = load_artifact()
        assert why is None, why

    def test_wet_road_correction_pulls_mu_down(self):
        """湿地观测偏高（危险方向）：修正必须把 μ 往下拉。"""
        mu_used, info = correct_mu(0.62, {"speed_mps": 25.0, "regime": "wet"},
                                   self.art)
        self.assertLess(mu_used, 0.62)
        self.assertEqual(info["source"], "semantic(inferred)")

    def test_correction_abs_clamped(self):
        """蒸馏表即使给出极端值，修正幅度也被 ±0.25 硬钳制。"""
        art = copy.deepcopy(self.art)
        for k in art["table"]:
            if k.startswith("wet"):
                art["table"][k] = -0.9              # 越界值
        mu_used, info = correct_mu(0.62, {"speed_mps": 25.0, "regime": "wet"}, art)
        self.assertGreaterEqual(0.62 - mu_used, -0.2501)
        self.assertLessEqual(0.62 - mu_used, 0.2501)

    def test_phys1_ceiling_respected(self):
        """PHYS1 不可逾越：修正后 a_max 仍 ≤ μ_used·g。"""
        f = frame(0.62)
        a, info = corrected_a_max(TRUCK, f, self.art)
        self.assertLessEqual(a, info["phys1_ceiling"] + 1e-9)
        self.assertTrue(info["clamped_by_phys1"] or a <= TRUCK["max_decel_mps2"])

    def test_missing_bucket_falls_back_to_raw(self):
        """桶缺失 → 保守回退（不修正），绝不编一个修正值。"""
        art = copy.deepcopy(self.art)
        for k in list(art["table"]):
            if k.startswith("snow"):
                del art["table"][k]
        mu_used, info = correct_mu(0.30, {"speed_mps": 5.0, "regime": "snow"}, art)
        self.assertEqual(info["source"], "raw")
        self.assertEqual(mu_used, 0.30)


if __name__ == "__main__":
    unittest.main()
