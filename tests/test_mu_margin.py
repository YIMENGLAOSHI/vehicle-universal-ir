# -*- coding: utf-8 -*-
"""test_mu_margin.py — μ 不确定度下界回归锁（回放结论的落地）。

要钉的因果链：**σ 变大 ⇒ a_max 变小 ⇒ 刹停距离变长 ⇒ 判级更保守**。
如果只加字段不影响判据，这几条断言必须挂（已用变异验证：把 mu_eff 写回 mu 即挂 4 条）。

另钉两条立场：
  · σ 大到吃掉全部附着时，**降级为极保守下界，而不是拒裁决**（与 PHYS1 两段式同一立场：
    拒裁决等于雨天无安全网）；
  · σ 缺省时行为与 0.2.0 完全一致（向后兼容，既有黄金向量/场景不得受影响）。
"""
import os
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(
    os.path.abspath(__file__))), "kernel"))
import physics as PH          # noqa: E402
import profiles as PR         # noqa: E402
import pipeline as P          # noqa: E402

CAR = PR.PROFILES["car"]


def frame(dist=60.0, **over):
    """注意：physics 读的是 frame['obstacle'] 子字典（适配器产出的真实形状），
    顶层 distance_m 是 raw 口径，不是 frame 口径——写错会得到"永远 ok"的假绿。"""
    f = {"chassis_type": "ground_wheel", "frame_id": "urn:vehicle-ir:frame:test-0001",
         "speed_mps": 20.0,
         "obstacle": {"present": True, "distance_m": dist, "closing_speed_mps": 0.0,
                      "target_class": "vehicle"},
         "friction_mu": 0.85, "friction_sigma": None, "depth_m": None,
         "altitude_m": None, "timestamp_ms": 1000, "age_budget_ms": 150,
         "sensor_health": {"vision": True, "radar": True, "imu": True}}
    f.update(over)
    return f


class TestMuMargin(unittest.TestCase):

    def test_sigma_absent_is_backwards_compatible(self):
        v0 = PH.compute_verdict(CAR, frame())
        v1 = PH.compute_verdict(CAR, frame(friction_sigma=None))
        self.assertEqual(v0["stopping_distance_m"], v1["stopping_distance_m"])
        self.assertIsNone(v1["friction_sigma"])
        self.assertTrue(v1["mu_margin_floored"] is False)

    def test_larger_sigma_always_longer_stop(self):
        """单调性：σ 增大，刹停距离不得变短（这是整件事的全部意义）。"""
        prev = None
        for sigma in (0.0, 0.05, 0.10, 0.20, 0.30):
            v = PH.compute_verdict(CAR, frame(friction_sigma=sigma))
            mu_eff = 0.85 - CAR.get("mu_confidence_k", 2.0) * sigma
            if mu_eff > 0:
                self.assertAlmostEqual(v["mu_effective"], mu_eff, places=5)
            if prev is not None:
                self.assertGreaterEqual(v["stopping_distance_m"], prev, sigma)
            prev = v["stopping_distance_m"]

    def test_margin_can_flip_severity(self):
        """同 μ 同速：σ=0 判 watch，σ=0.30 必须更保守（判级抬升）。"""
        ladder = ["ok", "watch", "critical", "collision_imminent"]
        a = PH.compute_verdict(CAR, frame(dist=64.0, friction_sigma=0.0))
        b = PH.compute_verdict(CAR, frame(dist=64.0, friction_sigma=0.30))
        self.assertGreater(ladder.index(b["severity"]), ladder.index(a["severity"]),
                           "%s vs %s" % (a["severity"], b["severity"]))

    def test_huge_sigma_degrades_instead_of_rejecting(self):
        v = PH.compute_verdict(CAR, frame(friction_sigma=0.60))   # 0.85-1.2 < 0
        self.assertTrue(v["mu_margin_floored"])
        self.assertAlmostEqual(v["mu_effective"], 0.02, places=6)
        self.assertEqual("collision_imminent", v["severity"])

    def test_invalid_sigma_rejected(self):
        for bad in (-0.01, "x", float("nan"), float("inf")):
            with self.assertRaises(PH.KernelError):
                PH.compute_verdict(CAR, frame(friction_sigma=bad))

    def test_negative_k_rejected(self):
        with self.assertRaises(PH.KernelError):
            PH.compute_verdict(dict(CAR, mu_confidence_k=-1.0),
                               frame(friction_sigma=0.1))

    def test_k_is_configurable_per_profile(self):
        v1 = PH.compute_verdict(dict(CAR, mu_confidence_k=1.0),
                                frame(friction_sigma=0.10))
        v2 = PH.compute_verdict(dict(CAR, mu_confidence_k=3.0),
                                frame(friction_sigma=0.10))
        self.assertAlmostEqual(v1["mu_effective"], 0.75, places=5)
        self.assertAlmostEqual(v2["mu_effective"], 0.55, places=5)
        self.assertGreater(v2["stopping_distance_m"], v1["stopping_distance_m"])

    def test_pipeline_passes_sigma_through(self):
        """端到端：raw 里的 σ 必须活着到 frame 与 verdict，不能在中途被吞。"""
        r = P.decide("car", {"speed_kmh": 72, "distance_m": 60, "friction_mu": 0.85,
                             "friction_sigma": 0.12, "timestamp_ms": 1000})
        self.assertEqual(0.12, r["frame"]["friction_sigma"])
        self.assertEqual(0.12, r["verdict"]["friction_sigma"])
        self.assertAlmostEqual(0.85 - 2.0 * 0.12, r["verdict"]["mu_effective"], places=5)

    def test_verdict_still_schema_valid(self):
        """新字段全部可选，verdict 仍通过本仓校验器（向后兼容的硬证据）。"""
        sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(
            os.path.abspath(__file__))), "tools"))
        import vehicle_check as VC
        for sigma in (None, 0.12, 0.60):
            v = PH.compute_verdict(CAR, frame(friction_sigma=sigma))
            errs = VC.check_one(v, VC.load_schema("verdict"))
            self.assertEqual([], errs, "sigma=%s -> %s" % (sigma, errs))

    def test_non_wheel_chassis_unaffected(self):
        r = P.decide("submarine", {"speed_mps": 5, "distance_m": 40,
                                   "closing_speed_mps": 2, "depth_m": 60,
                                   "timestamp_ms": 1000})
        self.assertIsNone(r["verdict"]["friction_sigma"])
        self.assertIsNone(r["verdict"]["mu_effective"])


if __name__ == "__main__":
    unittest.main()
