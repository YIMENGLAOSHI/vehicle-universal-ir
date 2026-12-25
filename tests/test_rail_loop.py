#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""tests/test_rail_loop.py — 铁路闭环的仓库侧校验（不重训，只验已提交工件）。

为什么要这么分：训练脚本在 training/（CI 的零依赖检查不覆盖该目录，也不该在 CI 里重跑拟合）。
本测试负责**防伪造**：工件完整性、钳制声明、分桶方向、物理单调性。
指标可复算性由 CI 步骤 `python3 training/train_rail_mu.py --check` 负责。

数据性质：rail.py 是 Polach 形式的文献锚定仿真器，本闭环是**机理验证**（FIXTURE_ONLY），
不是线路实测——测试里也要把这句话钉住，防止工件被当成实测证据引用。
"""
import json
import os
import sys
import unittest

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "kernel"))

import rail                                  # noqa: E402
import semantic_bridge                       # noqa: E402

ART = os.path.join(ROOT, "training", "artifacts", "rail_mu_table.json")


def load():
    art, why = semantic_bridge.load_artifact(ART)
    if art is None:
        raise AssertionError("工件未过桥校验: %s" % why)
    return art


class TestArtifact(unittest.TestCase):

    def test_integrity_and_bounds(self):
        art = load()
        self.assertEqual(art["bounds"]["correction_abs_max"],
                         semantic_bridge.CORRECTION_ABS_MAX)

    def test_fixture_only_labelled(self):
        """工件必须自带"非线路实测"声明，否则会被误当真实验证引用。"""
        art = load()
        self.assertIn("FIXTURE_ONLY", art["data"])

    def test_nine_bins_and_direction(self):
        art = load()
        for reg in rail.POLACH:
            for bi in range(len(art["speed_buckets"])):
                self.assertIn("%s|b%d" % (reg, bi), art["table"],
                              "桶缺失会触发保守回退，不该发生在标定覆盖内")
        # 方向：观测一律偏乐观 ⇒ 修正必须非正（向下修）
        for k, v in art["table"].items():
            self.assertLessEqual(v, 0.0, "%s 修正为正，与『估计偏乐观』方向矛盾" % k)
            self.assertGreaterEqual(v, -semantic_bridge.CORRECTION_ABS_MAX)

    def test_degraded_states_need_larger_absolute_correction_than_dry(self):
        """能站住的排序：干态乐观偏差最小 ⇒ 绝对修正最小。

        注意（曾写错过的版本）：不能断言"污染态比湿态更保守"。
        绝对残差 = μ_true ×(倍率−1)，污染态 μ 更小但倍率更大，两者相抵，
        实测 wet=-0.0807 与 contaminated=-0.0772 几乎同级——
        相对偏差单调，绝对修正不单调。
        """
        art = load()
        b = 0
        dry = abs(art["table"]["dry|b%d" % b])
        wet = abs(art["table"]["wet|b%d" % b])
        con = abs(art["table"]["contaminated|b%d" % b])
        self.assertLess(dry, wet, "干态修正不该比湿态更大")
        self.assertLess(dry, con, "干态修正不该比污染态更大")


class TestRailPhysics(unittest.TestCase):

    def test_brake_wave_monotone(self):
        short = rail.brake_wave_delay_s(300)
        long_ = rail.brake_wave_delay_s(1050)
        self.assertGreater(long_, short)
        self.assertAlmostEqual(long_ / short, 1050 / 300, places=3)

    def test_effective_reaction_includes_wave(self):
        self.assertGreater(rail.effective_reaction_s(800),
                           rail.RAIL_FREIGHT["reaction_time_s"])

    def test_stopping_monotone_in_speed(self):
        a = rail.achievable_decel("dry")
        ds = [rail.stopping_distance_m(v, a, 1.5) for v in (5, 15, 27.8)]
        self.assertEqual(sorted(ds), ds)
        self.assertGreater(ds[-1], 4 * ds[0])

    def test_wet_adhesion_below_dry(self):
        self.assertLess(rail.achievable_decel("wet"), rail.achievable_decel("dry"))
        self.assertLess(rail.achievable_decel("contaminated"),
                        rail.achievable_decel("wet"))

    def test_unknown_regime_rejected(self):
        """不认识的表面条件必须报错，不许回退到 dry。"""
        with self.assertRaises(KeyError):
            rail.polach_mu("leaf_fall", 0.02)

    def test_negative_train_length_rejected(self):
        with self.assertRaises(ValueError):
            rail.brake_wave_delay_s(-10)

    def test_profiles_sim_only(self):
        self.assertTrue(rail.RAIL_FREIGHT["sim_only"])


class TestBridgeOnRail(unittest.TestCase):
    """桥在铁路形态上的行为：越界被钳、缺桶保守回退。"""

    def test_clamped_to_bound(self):
        art = load()
        # 人为给一个远超钳制的修正值，桥必须截到 ±0.25
        fake = dict(art)
        fake["table"] = {k: -0.9 for k in art["table"]}
        mu, info = semantic_bridge.correct_mu(
            0.5, {"speed_mps": 20.0, "regime": "wet"}, fake)
        self.assertAlmostEqual(info["correction"], -0.25)
        self.assertTrue(info["clamped"] or mu < 0.5)

    def test_missing_bucket_falls_back_conservatively(self):
        art = load()
        fake = dict(art)
        fake["table"] = {}
        mu, info = semantic_bridge.correct_mu(
            0.30, {"speed_mps": 20.0, "regime": "wet"}, fake)
        self.assertEqual(mu, 0.30)
        self.assertEqual(info["source"], "raw")
        self.assertIn("桶缺失", info["why"])

    def test_phys1_ceiling_always_applied(self):
        """档案声称再高，a_max 也不能越过 μ·g。"""
        art = load()
        prof = dict(rail.RAIL_FREIGHT, max_decel_mps2=9.0)   # 声称 0.92 g
        frame = {"speed_mps": 20.0, "friction_mu": 0.12, "sensor_temp_c": 10.0}
        a_max, info = semantic_bridge.corrected_a_max(prof, frame, art)
        self.assertLessEqual(a_max, 0.12 * rail.G + 1e-9)
        self.assertTrue(info["clamped_by_phys1"] or a_max <= prof["max_decel_mps2"])


class LiteratureParams(unittest.TestCase):
    """--params 模式的两把锁：公式逐位对得上，出处字段不许消失。"""

    def test_standard_mu_formulas_pinned(self):
        """《列车牵引计算规程》口径公式逐位复算（系数抄错就挂）。

        注：standard_mu 返回保留 5 位小数，故断言精度取 places=4。
        """
        # dry = 0.0624 + 45.60/(260+v)；wet = 0.0405 + 13.55/(120+v)，v 单位 km/h
        self.assertAlmostEqual(rail.standard_mu(90, "dry"),
                               0.0624 + 45.60 / 350.0, places=4)
        self.assertAlmostEqual(rail.standard_mu(120, "dry"),
                               0.0624 + 45.60 / 380.0, places=4)
        self.assertAlmostEqual(rail.standard_mu(90, "wet"),
                               0.0405 + 13.55 / 210.0, places=4)
        self.assertAlmostEqual(rail.standard_mu(120, "wet"),
                               0.0405 + 13.55 / 240.0, places=4)
        # 速度越高粘着越低（两个方向都必须单调，抄反系数会破坏它）
        self.assertGreater(rail.standard_mu(20, "dry"), rail.standard_mu(120, "dry"))
        self.assertGreater(rail.standard_mu(20, "wet"), rail.standard_mu(120, "wet"))

    def test_standard_mu_rejects_invention(self):
        """规程口径没有 contaminated 档——要它就必须报错，不许顺手发明一个。"""
        with self.assertRaises(KeyError):
            rail.standard_mu(90, "contaminated")
        with self.assertRaises(ValueError):
            rail.standard_mu(-5, "dry")

    def test_params_file_carries_provenance(self):
        """参数文件必须自带出处与"仍未核实"清单——防止日后被当成实测引用。"""
        prm = rail.load_params()
        self.assertEqual(prm["provenance"], "LITERATURE_CITED")
        self.assertIn("source", prm["adhesion"])
        self.assertIsInstance(prm["brake_wave_speed"]["sources"], list)
        self.assertGreaterEqual(len(prm["brake_wave_speed"]["sources"]), 2)
        lo, hi = prm["brake_wave_speed"]["emergency_mps_range"]
        self.assertTrue(lo <= prm["brake_wave_speed"]["value_used_mps"] <= hi)
        self.assertGreaterEqual(len(prm["still_unverified"]), 3)


if __name__ == "__main__":
    unittest.main()
