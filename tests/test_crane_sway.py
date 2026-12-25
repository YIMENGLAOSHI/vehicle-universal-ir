# -*- coding: utf-8 -*-
"""test_crane_sway.py — 塔吊防摇内核回归锁（第二行业闭环）。

三类断言：
  1. 教科书物理量逐位可复算（周期/稳态偏角/残摆分量）；
  2. 整形必须买回余量：同工况 shaped 余量 ≥ naive，模型准时严格变好；
  3. 档案纪律：绳长/加速度越界必须拒（CRA1/CRA2/CRA3）。

拆项即挂（手动变异验证过）：
  - 周期公式把 L/g 写成 g/L → 周期断言全挂；
  - 残摆分量恒为 1（整形退化）→ "必须买回余量"断言挂；
  - 包络判定不看余量 → 判级断言挂。
"""
import math, sys, os, unittest
sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(
    os.path.abspath(__file__))), "kernel"))
import crane as CR

G = CR.G


class TextbookPhysics(unittest.TestCase):

    def test_sway_period_formula(self):
        """T = 2π√(L/g)：L=10m → 6.344s 量级；四倍绳长周期翻倍。"""
        t10 = CR.sway_period_s(10.0)
        self.assertAlmostEqual(t10, 2.0 * math.pi * math.sqrt(10.0 / G), places=6)
        self.assertAlmostEqual(CR.sway_period_s(40.0), 2.0 * t10, places=6)

    def test_steady_deflection_formula(self):
        """θ_ss = arctan(a/g)：a=0.6, g=9.81 → 3.50°。"""
        self.assertAlmostEqual(CR.steady_deflection_rad(0.6),
                               math.atan(0.6 / G), places=9)
        self.assertAlmostEqual(math.degrees(CR.steady_deflection_rad(0.6)),
                               3.50, delta=0.01)

    def test_residual_fraction_extremes(self):
        """V(1)=0（模型准→零残摆）；V(0)=1（整形失效）；V(1.1)≈15.6%。"""
        self.assertAlmostEqual(CR.residual_fraction(1.0), 0.0, places=9)
        self.assertAlmostEqual(CR.residual_fraction(0.0), 1.0, places=9)
        self.assertAlmostEqual(CR.residual_fraction(1.1),
                               abs(math.cos(math.pi * 1.1 / 2)), places=9)

    def test_zv_shape_half_period_apart(self):
        """ZV 双脉冲：各半幅，间隔恰为半周期。"""
        s = CR.shape_zv(0.5, 20.0)
        T = CR.sway_period_s(20.0)
        self.assertEqual(len(s["pulses"]), 2)
        self.assertAlmostEqual(s["pulses"][0]["a_mps2"], 0.25, places=9)
        self.assertAlmostEqual(s["pulses"][1]["a_mps2"], 0.25, places=9)
        self.assertAlmostEqual(s["pulses"][1]["t_s"], T / 2.0, places=3)


class ShapingBuysMargin(unittest.TestCase):

    def test_shaped_must_be_no_worse_than_naive(self):
        """同工况 shaped 余量 ≥ naive（任何频率比下都不许倒贴）。"""
        for delta in (0.8, 1.0, 1.05, 1.2):
            v = CR.adjudicate({"rope_len_m": 30.0, "trolley_accel_mps2": 0.5,
                               "freq_ratio": delta})
            self.assertGreaterEqual(v["margin_shaped_m"], v["margin_naive_m"],
                                    "δ=%s: shaped 倒贴了" % delta)

    def test_perfect_model_zero_residual(self):
        """模型准时残摆严格为零 → 余量买回整段摆幅（可证伪的机理声明）。"""
        v = CR.adjudicate({"rope_len_m": 30.0, "trolley_accel_mps2": 0.5,
                           "freq_ratio": 1.0})
        self.assertAlmostEqual(v["excursion_shaped_m"], 0.0, places=6)
        self.assertAlmostEqual(v["gained_m"], v["excursion_naive_m"], places=3)

    def test_model_error_eats_gain(self):
        """δ=1.1 → 残摆≈15.6%：买回量必须相应缩水（不许写死"总是有效"）。"""
        v = CR.adjudicate({"rope_len_m": 30.0, "trolley_accel_mps2": 0.5,
                           "freq_ratio": 1.1})
        self.assertAlmostEqual(v["residual_fraction"],
                               abs(math.cos(math.pi * 1.1 / 2)), places=4)
        # 买回量缩水：gained < 完整摆幅（残摆不再为零）
        self.assertLess(v["gained_m"], v["excursion_naive_m"] - 1e-9)
        # 但即使有 10% 模型误差，shaped 余量仍优于 naive（这就是整形的意义）
        self.assertGreater(v["margin_shaped_m"], v["margin_naive_m"])

    def test_severity_ladder_follows_margin(self):
        """判级跟随余量：δ=1.1 时残摆≈0.239m——大边界 ok；0.27m critical；0.15m 越界。"""
        base = {"rope_len_m": 30.0, "trolley_accel_mps2": 0.5, "freq_ratio": 1.1}
        self.assertEqual(CR.adjudicate(dict(base, boundary_distance_m=8.0))["severity"],
                         "ok")
        self.assertEqual(CR.adjudicate(dict(base, boundary_distance_m=0.27))["severity"],
                         "critical")
        v = CR.adjudicate(dict(base, boundary_distance_m=0.15))
        self.assertEqual(v["severity"], "collision_imminent")
        self.assertEqual(v["required_action_class"], "stop")

    def test_fixture_only_label_pinned(self):
        """档案必须自我声明 FIXTURE_ONLY——防止日后被当成实测引用。"""
        self.assertEqual(CR.CRANE_PROFILE["data"], "FIXTURE_ONLY")
        self.assertEqual(CR.adjudicate({"rope_len_m": 30.0,
                                        "trolley_accel_mps2": 0.4})["data"],
                         "FIXTURE_ONLY")


class ProfileDiscipline(unittest.TestCase):

    def test_rope_out_of_bounds_rejected(self):
        with self.assertRaises(ValueError):
            CR.adjudicate({"rope_len_m": 5.0, "trolley_accel_mps2": 0.5})
        with self.assertRaises(ValueError):
            CR.adjudicate({"rope_len_m": 120.0, "trolley_accel_mps2": 0.5})

    def test_accel_out_of_bounds_rejected(self):
        with self.assertRaises(ValueError):
            CR.adjudicate({"rope_len_m": 30.0, "trolley_accel_mps2": 0.9})
        with self.assertRaises(ValueError):
            CR.adjudicate({"rope_len_m": 30.0, "trolley_accel_mps2": -0.1})

    def test_bad_freq_ratio_rejected(self):
        with self.assertRaises(ValueError):
            CR.adjudicate({"rope_len_m": 30.0, "trolley_accel_mps2": 0.5,
                           "freq_ratio": 0.0})

    def test_maintain_when_no_accel(self):
        v = CR.adjudicate({"rope_len_m": 30.0, "trolley_accel_mps2": 0.0})
        self.assertEqual(v["required_action_class"], "maintain")
        self.assertIsNone(v["shaped_command"])


if __name__ == "__main__":
    unittest.main()
