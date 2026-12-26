# -*- coding: utf-8 -*-
"""test_feedback.py — 执行器反馈闭环回归锁（外部审阅 §2.2 短板项）。

核心立场：**没核对反馈就不能把"已下发"当"已生效"**。
每条规则都要能被断言，且拆项即挂（已做变异验证）：
  · 去掉超时判定 → test_timeout_escalates 挂
  · 把"无反馈"当作一致 → test_pending_feedback_not_confirmed 挂
  · 容忍度放宽到永远通过 → test_inconsistent_response 挂
  · 不检查越权反馈 → test_missing_readback_flagged 挂
"""
import os
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(
    os.path.abspath(__file__))), "kernel"))
import feedback as FB          # noqa: E402
import profiles as PR           # noqa: E402
import pipeline as P           # noqa: E402


def decide_72(sigma=None, now_ms=1000):
    raw = {"speed_kmh": 72, "distance_m": 30, "closing_speed_mps": 0,
           "friction_mu": 0.85, "timestamp_ms": 1000}
    if sigma is not None:
        raw["friction_sigma"] = sigma
    return P.decide("car", raw, now_ms=now_ms)


class TestFeedback(unittest.TestCase):

    def test_no_payload_needs_no_feedback(self):
        r = P.decide("car", {"speed_kmh": 10, "distance_m": 200, "closing_speed_mps": 0,
                             "friction_mu": 0.9, "timestamp_ms": 1000}, now_ms=1000)
        if not r["command"].get("payload"):
            out = FB.check(r["command"], r["verdict"], None, PR.PROFILES["car"], 1000)
            self.assertTrue(out["consistent"])
            self.assertFalse(out["checked"])

    def test_timeout_escalates(self):
        r = decide_72()
        out = FB.check(r["command"], r["verdict"], None, PR.PROFILES["car"],
                       r["issued_at_ms"] + 5000, issued_at_ms=r["issued_at_ms"])
        self.assertIn("FB1", out["codes"], out)
        self.assertEqual("escalate", out["escalate"])
        self.assertFalse(out["consistent"])

    def test_pending_feedback_not_confirmed(self):
        """在时限内没收到反馈＝未确认，绝不得判为一致。"""
        r = decide_72()
        out = FB.check(r["command"], r["verdict"], None, PR.PROFILES["car"],
                       r["issued_at_ms"] + 10, issued_at_ms=r["issued_at_ms"])
        self.assertIn("FB2", out["codes"])
        self.assertEqual("hold_pending", out["escalate"])
        self.assertFalse(out["consistent"])

    def test_consistent_feedback_passes(self):
        r = decide_72()
        demanded = r["verdict"]["a_max_mps2"] * (r["command"]["a_target_frac"] or 0)
        fb = {"applied_pct": 100, "achieved_accel_mps2": -demanded, "actuator_ok": True}
        out = FB.check(r["command"], r["verdict"], fb, PR.PROFILES["car"],
                       r["issued_at_ms"] + 40, issued_at_ms=r["issued_at_ms"])
        self.assertEqual([], out["codes"], out)
        self.assertTrue(out["consistent"])

    def test_inconsistent_response(self):
        r = decide_72()
        fb = {"applied_pct": 100, "achieved_accel_mps2": -0.5, "actuator_ok": True}
        out = FB.check(r["command"], r["verdict"], fb, PR.PROFILES["car"],
                       r["issued_at_ms"] + 40, issued_at_ms=r["issued_at_ms"])
        self.assertIn("FB3", out["codes"], out)
        self.assertGreater(out["residual_gap_mps2"], 0)
        self.assertNotEqual("none", out["escalate"])

    def test_saturation_needs_feedback_side_evidence(self):
        """饱和只能由执行器自报确认——内核要求本就来自 μ_eff 上限，
        自己推断"能力不足"等于循环论证。"""
        r = decide_72(sigma=0.30)          # μ_eff=0.25 → 内核要求 ≈2.45 m/s²
        # 实车回报上限只有 1.5（缺口 0.95，超出容差 max(0.35, 0.20·2.45)=0.49）
        fb = {"applied_pct": 100, "achieved_accel_mps2": -1.5, "actuator_ok": True,
              "ceiling_mps2": 1.5}
        out = FB.check(r["command"], r["verdict"], fb, PR.PROFILES["car"],
                       r["issued_at_ms"] + 40, issued_at_ms=r["issued_at_ms"])
        self.assertIn("FB3", out["codes"], out)
        self.assertIn("FB5", out["codes"], out)
        self.assertEqual("escalate", out["escalate"])

    def test_ecu_at_limit_flag_alone_triggers_saturation(self):
        r = decide_72()
        fb = {"applied_pct": 100, "achieved_accel_mps2": -1.0, "actuator_ok": True,
              "actuator_at_limit": True}
        out = FB.check(r["command"], r["verdict"], fb, PR.PROFILES["car"],
                       r["issued_at_ms"] + 40, issued_at_ms=r["issued_at_ms"])
        self.assertIn("FB5", out["codes"], out)

    def test_shortfall_without_evidence_is_redecide_not_saturation(self):
        """没报极限也没报上限 → 只是不一致，不得冒充"已饱和"结论。"""
        r = decide_72()
        fb = {"applied_pct": 100, "achieved_accel_mps2": -1.0, "actuator_ok": True}
        out = FB.check(r["command"], r["verdict"], fb, PR.PROFILES["car"],
                       r["issued_at_ms"] + 40, issued_at_ms=r["issued_at_ms"])
        self.assertIn("FB3", out["codes"])
        self.assertNotIn("FB5", out["codes"], out)
        self.assertEqual("redecide", out["escalate"])

    def test_actuator_self_report_failure(self):
        r = decide_72()
        demanded = r["verdict"]["a_max_mps2"] * (r["command"]["a_target_frac"] or 0)
        fb = {"applied_pct": 100, "achieved_accel_mps2": -demanded, "actuator_ok": False}
        out = FB.check(r["command"], r["verdict"], fb, PR.PROFILES["car"],
                       r["issued_at_ms"] + 40, issued_at_ms=r["issued_at_ms"])
        self.assertIn("FB2", out["codes"])
        self.assertEqual("escalate", out["escalate"])

    def test_missing_readback_flagged(self):
        """指令要求制动，反馈却没给 applied 回读 → FB4（链路上有东西没接上）。"""
        r = decide_72()
        demanded = r["verdict"]["a_max_mps2"] * (r["command"]["a_target_frac"] or 0)
        fb = {"achieved_accel_mps2": -demanded, "actuator_ok": True}
        out = FB.check(r["command"], r["verdict"], fb, PR.PROFILES["car"],
                       r["issued_at_ms"] + 40, issued_at_ms=r["issued_at_ms"])
        self.assertIn("FB4", out["codes"], out)

    def test_no_accel_readback_is_not_silently_ok(self):
        r = decide_72()
        fb = {"applied_pct": 100, "actuator_ok": True}
        out = FB.check(r["command"], r["verdict"], fb, PR.PROFILES["car"],
                       r["issued_at_ms"] + 40, issued_at_ms=r["issued_at_ms"])
        self.assertIn("FB2", out["codes"], out)
        self.assertFalse(out["consistent"])

    def test_missing_issued_time_raises(self):
        r = decide_72()
        cmd = dict(r["command"])
        with self.assertRaises(FB.FeedbackError):
            FB.check(cmd, r["verdict"], {"applied_pct": 100}, PR.PROFILES["car"], 2000)

    def test_issued_at_ms_is_deterministic(self):
        a = decide_72()
        b = decide_72()
        self.assertEqual(a["issued_at_ms"], b["issued_at_ms"])
        self.assertEqual(1000, a["issued_at_ms"])


if __name__ == "__main__":
    unittest.main()
