# -*- coding: utf-8 -*-
"""test_semantic_ood.py — 语义桥的分布外（OOD）与漂移回归（发展方针 §4.2 第 3/4 类）。

已有的 test_semantic_bridge.py 覆盖了哈希、篡改、方向、限幅、PHYS1、桶缺失；
本文件补两类**当时没有**的：
  3. 分布外输入：未知枚举、缺失字段、非有限速度、负速度、μ 非法 ——
     要求「不抛未捕获异常 + 保守降级」，尤其**不得凭空造附着力**；
  4. 漂移回归：用同一生成器换种子重采样，修正后 MAE 必须仍优于观测基线，
     且不超过工件声明 model_mae 的容忍倍数——数字退化就阻断合入。
"""
import json
import os
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(
    os.path.abspath(__file__))), "kernel"))
sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(
    os.path.abspath(__file__))), "training"))
import semantic_bridge as SB        # noqa: E402
import data_gen                     # noqa: E402
import profiles as PR               # noqa: E402

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
ART = json.load(open(os.path.join(ROOT, "training", "artifacts",
                                  "semantic_mu_table.json"), encoding="utf-8"))
CAR = PR.PROFILES["car"]
REGIMES = ("dry", "wet", "snow", "muddy")


def regime_of(r):
    """data_gen 用 one-hot 存 regime，这里还原成表键用的字符串。"""
    hits = [x for x in REGIMES if r.get("regime_" + x)]
    return hits[0] if hits else "dry"


def mae_on(rows):
    errs = []
    for r in rows:
        mu_fix, _ = SB.correct_mu(r["mu_obs"], {"speed_mps": r["speed_mps"],
                                                "regime": regime_of(r)}, ART)
        errs.append(abs(mu_fix - r["mu_true"]))
    return sum(errs) / len(errs)


class TestOOD(unittest.TestCase):

    def _feats(self, **kw):
        base = {"speed_mps": 20.0, "regime": "wet"}
        base.update(kw)
        return base

    def test_unknown_regime_falls_back_raw(self):
        mu, info = SB.correct_mu(0.5, self._feats(regime="ice"), ART)
        self.assertEqual(0.5, mu)
        self.assertEqual("raw", info["source"])

    def test_missing_regime_does_not_raise_keyerror(self):
        """原实现 KeyError: 'regime'——调用方拿到的是崩溃而不是降级。"""
        mu, info = SB.correct_mu(0.5, {"speed_mps": 20.0}, ART)
        self.assertEqual(0.5, mu)
        self.assertTrue(info.get("rejected_input"))
        self.assertEqual("raw", info["source"])

    def test_non_string_regime_rejected(self):
        for bad in (None, 7, {"a": 1}):
            mu, info = SB.correct_mu(0.5, self._feats(regime=bad), ART)
            self.assertEqual(0.5, mu, bad)
            self.assertTrue(info.get("rejected_input"), bad)

    def test_non_finite_speed_never_bucketed(self):
        """NaN/inf 速度必须拒修正——原实现把它塞进桶里照常输出。"""
        for bad in (float("nan"), float("inf"), -float("inf")):
            mu, info = SB.correct_mu(0.5, self._feats(speed_mps=bad), ART)
            self.assertEqual(0.5, mu, bad)
            self.assertTrue(info.get("rejected_input"), bad)
        mu, info = SB.correct_mu(0.5, self._feats(speed_mps="fast"), ART)
        self.assertTrue(info.get("rejected_input"))

    def test_negative_speed_rejected(self):
        mu, info = SB.correct_mu(0.5, self._feats(speed_mps=-5.0), ART)
        self.assertEqual(0.5, mu)
        self.assertTrue(info.get("rejected_input"))

    def test_mu_zero_does_not_fabricate_grip(self):
        """原实现把 μ≤0 地板到 0.05 → 凭空 0.49 m/s²。修后不得高于观测 μ。"""
        a_max, info = SB.corrected_a_max(CAR, {"speed_mps": 15.0, "friction_mu": 0.0,
                                               "sensor_temp_c": 10.0}, ART)
        self.assertLessEqual(a_max, 1e-9)
        mu_used, _ = SB.correct_mu(0.0, {"speed_mps": 15.0, "regime": "wet"}, ART)
        self.assertLessEqual(mu_used, 0.0)

    def test_mu_small_not_lifted_above_observation(self):
        mu_used, _ = SB.correct_mu(0.02, {"speed_mps": 15.0, "regime": "wet"}, ART)
        self.assertLessEqual(mu_used, 0.02 + 1e-9)

    def test_invalid_mu_raises_typed_error(self):
        """负 μ / μ>1.4 / 非数值：抛 BridgeInputError（ValueError 子类，调用方可捕获）。"""
        for bad in (-1.0, 2.0, "x", float("nan")):
            with self.assertRaises(SB.BridgeInputError):
                SB.corrected_a_max(CAR, {"speed_mps": 15.0, "friction_mu": bad,
                                         "sensor_temp_c": 10.0}, ART)
            self.assertTrue(issubclass(SB.BridgeInputError, ValueError))

    def test_missing_speed_raises_typed_error(self):
        with self.assertRaises(SB.BridgeInputError):
            SB.corrected_a_max(CAR, {"friction_mu": 0.7}, ART)


class TestDriftRegression(unittest.TestCase):

    def test_bridge_beats_obs_baseline_on_fresh_seed(self):
        """换种子重采样（不是训练种子），修正后 MAE 必须仍优于观测基线。"""
        rows = data_gen.gen_wheeled(n=1500, seed=20269999)
        mae_raw = sum(abs(r["mu_obs"] - r["mu_true"]) for r in rows) / len(rows)
        mae_fix = mae_on(rows)
        self.assertLess(mae_fix, mae_raw,
                        "修正反而更差：%.4f vs %.4f" % (mae_fix, mae_raw))
        self.assertLess(mae_fix, ART["metrics"]["obs_baseline_mae"],
                        "已劣于工件声明的观测基线 %s" % ART["metrics"]["obs_baseline_mae"])

    def test_mae_within_declared_tolerance(self):
        """漂移门：与工件声明 model_mae 的偏离不得超过 35%（超出即阻断）。"""
        rows = data_gen.gen_wheeled(n=1500, seed=20269999)
        mae = mae_on(rows)
        cap = ART["metrics"]["model_mae"] * 1.35
        self.assertLessEqual(mae, cap,
                             "MAE 漂移 %.4f > 容忍上限 %.4f（声明 %.4f）"
                             % (mae, cap, ART["metrics"]["model_mae"]))

    def test_correction_respects_abs_max_on_extreme_request(self):
        """极端修正请求（表值被改到 ±5）仍被 ±0.25 硬钳制。"""
        tampered = json.loads(json.dumps(ART))
        for k in list(tampered["table"]):
            tampered["table"][k] = 5.0
        mu, info = SB.correct_mu(0.5, {"speed_mps": 20.0, "regime": "wet"}, tampered)
        self.assertLessEqual(mu, 0.5 + SB.CORRECTION_ABS_MAX + 1e-9)
        # 幅值钳制必须留痕——不留痕的钳制等于静默改数据
        self.assertTrue(info.get("correction_clamped"), info)


if __name__ == "__main__":
    unittest.main()
