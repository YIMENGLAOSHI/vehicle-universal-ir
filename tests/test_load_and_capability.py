# -*- coding: utf-8 -*-
"""test_load_and_capability.py — 载重/坡度模型 与 规避能力门 的回归锁。

来源：TRX 适配评审时实测出的两类问题
  1) 声称"紧急规避"但转角为 0 的指令照常放行（回执与行为不一致）；
  2) 档案里有 mass_kg，但内核从不使用它 —— 字段存在 ≠ 模型生效。
"""
import copy
import os
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
                                "kernel"))
import arbiter            # noqa: E402
import physics            # noqa: E402
import profiles           # noqa: E402

CAR = profiles.PROFILES["car"]


def frame(speed=20.0, dist=40.0, mu=0.85, grade=None, trailer=None, ts=1000):
    f = {"frame_id": "urn:vehicle-ir:frame:gw:%d" % ts, "chassis_type": "ground_wheel",
         "timestamp_ms": ts, "age_budget_ms": 200, "speed_mps": speed,
         "friction_mu": mu,
         "obstacle": {"present": True, "distance_m": dist, "closing_speed_mps": 0.0}}
    if grade is not None:
        f["grade_pct"] = grade
    if trailer is not None:
        f["trailer_mass_kg"] = trailer
    return f


def verdict(profile, f):
    return physics.compute_verdict(profile, f, now_ms=f["timestamp_ms"])


class TestEvadeCapability(unittest.TestCase):
    def test_no_steer_envelope_cannot_claim_evade(self):
        """有 steer_deg 字段但没有包络 → 不得升级 evade（旧实现会放行且转角=0）。"""
        prof = copy.deepcopy(CAR)
        prof["actuators"]["envelope"].pop("steer_deg")
        v = verdict(prof, frame(dist=5.0))
        self.assertEqual("collision_imminent", v["severity"])
        self.assertEqual("stop", arbiter.effective_action(v, prof, "fast_override", evade=True))
        cmd = arbiter.build_command(v, prof, "fast_override", evade=True)
        self.assertNotIn("steer_deg", cmd["payload"], "不该给出一个来源不明的转角")

    def test_low_speed_lock_blocks_evade(self):
        prof = copy.deepcopy(CAR)
        prof["steer_min_speed_mps"] = 14.3          # ~32 mph
        v = verdict(prof, frame(speed=8.0, dist=5.0))
        self.assertEqual("stop", arbiter.effective_action(v, prof, "fast_override", True))
        ok, why = arbiter.directional_capability(prof, 8.0)
        self.assertFalse(ok)
        self.assertTrue(any("CAP2" in w for w in why), why)

    def test_above_lock_speed_evade_allowed(self):
        prof = copy.deepcopy(CAR)
        prof["steer_min_speed_mps"] = 14.3
        v = verdict(prof, frame(speed=20.0, dist=5.0))
        self.assertEqual("evade", arbiter.effective_action(v, prof, "fast_override", True))

    def test_unknown_threshold_is_declared_not_invented(self):
        """没登记阈值时只校验机构存在，并显式留 UNKNOWN——不替真车编速度门。"""
        ok, why = arbiter.directional_capability(CAR, 5.0)
        self.assertTrue(ok)
        self.assertTrue(any("UNKNOWN" in w for w in why), why)

    def test_aircraft_evade_uses_pitch_not_steering(self):
        """固定翼的规避是俯仰/爬升，不能被轮式口径误判为"无能力"（我第一版犯过）。"""
        fw = profiles.PROFILES["fixed_wing"]
        f = {"frame_id": "urn:vehicle-ir:frame:fw:1", "chassis_type": "fixed_wing",
             "timestamp_ms": 1, "age_budget_ms": 400, "speed_mps": 40.0, "altitude_m": 300.0,
             "obstacle": {"present": True, "distance_m": 10.0, "closing_speed_mps": 0.0}}
        v = physics.compute_verdict(fw, f, now_ms=1)
        ok, _ = arbiter.directional_capability(fw, v.get("speed_mps"))
        self.assertTrue(ok, "飞行器应有方向能力（俯仰/爬升）")


class TestReceiptMatchesAction(unittest.TestCase):
    def test_detects_zero_steering_evade(self):
        v = verdict(CAR, frame(dist=5.0))
        cmd = arbiter.build_command(v, CAR, "fast_override", evade=True)
        cmd["a_target_frac"] = 0.6
        cmd["payload"]["steer_deg"] = 0
        bad = arbiter.receipt_action_consistency(cmd, CAR, v)
        self.assertTrue(any("EV1" in b and "规避" in b for b in bad), bad)

    def test_consistent_evade_passes(self):
        v = verdict(CAR, frame(dist=5.0))
        cmd = arbiter.build_command(v, CAR, "fast_override", evade=True)
        self.assertEqual([], arbiter.receipt_action_consistency(cmd, CAR, v))

    def test_detects_brake_frac_mismatch(self):
        v = verdict(CAR, frame(dist=5.0))
        cmd = arbiter.build_command(v, CAR, "fast_override")
        cmd["payload"]["brake_pct"] = 40.0          # 档位 stop 应为 100
        bad = arbiter.receipt_action_consistency(cmd, CAR, v)
        self.assertTrue(any("EV1 制动" in b for b in bad), bad)

    def test_slow_lane_has_no_execution_fields(self):
        v = verdict(CAR, frame(dist=5.0))
        cmd = arbiter.build_command(v, CAR, "slow_advice", advisory_text="注意前方")
        self.assertEqual({}, cmd["payload"])
        self.assertEqual([], arbiter.receipt_action_consistency(cmd, CAR, v))


class TestMassModel(unittest.TestCase):
    def test_mass_field_alone_does_nothing_and_says_so(self):
        """关键诚实点：只有质量、没有实测参考质量时，模型必须声明未生效，
        不能假装"考虑了载重"。"""
        f = frame(trailer=3500.0)
        v = verdict(CAR, f)
        self.assertEqual("absent_no_ref_mass", v["mass_model"])
        base = verdict(CAR, frame())
        self.assertAlmostEqual(base["stopping_distance_m"], v["stopping_distance_m"], places=3)

    def test_trailer_reduces_available_decel_when_ref_registered(self):
        prof = copy.deepcopy(CAR)
        prof["brake_ref_mass_kg"] = CAR["mass_kg"]
        bare = verdict(prof, frame(dist=200.0))
        towed = verdict(prof, frame(dist=200.0, trailer=3500.0))
        self.assertLess(towed["a_max_mps2"], bare["a_max_mps2"])
        self.assertGreater(towed["stopping_distance_m"], bare["stopping_distance_m"])
        self.assertEqual("torque_scaled", towed["mass_model"])
        self.assertEqual(3500.0, towed["trailer_mass_kg"])

    def test_no_trailer_is_bit_identical_to_old_behaviour(self):
        """向后兼容：不给新字段时，刹停距离必须与加模型之前一致。"""
        v = verdict(CAR, frame(dist=120.0))
        expect = (v["speed_mps"] ** 2) / (2 * v["a_max_mps2"]) + v["reaction_distance_m"]
        self.assertAlmostEqual(expect, v["stopping_distance_m"], places=2)


class TestGradeModel(unittest.TestCase):
    def test_level_is_identity(self):
        a = verdict(CAR, frame(dist=120.0))
        b = verdict(CAR, frame(dist=120.0, grade=0.0))
        self.assertAlmostEqual(a["stopping_distance_m"], b["stopping_distance_m"], places=6)
        self.assertEqual(0.0, b["grade_term_mps2"])

    def test_downhill_increases_stopping_distance(self):
        flat = verdict(CAR, frame(dist=150.0))
        down = verdict(CAR, frame(dist=150.0, grade=8.0))
        self.assertGreater(down["grade_term_mps2"], 0.0)
        self.assertLess(down["a_max_mps2"], flat["a_max_mps2"])
        self.assertGreater(down["stopping_distance_m"], flat["stopping_distance_m"])

    def test_extreme_downhill_floors_instead_of_refusing(self):
        """下坡到几乎刹不住时不拒裁（拒裁=没有安全网），而是钳下界并留痕。"""
        prof = copy.deepcopy(CAR)
        prof["max_decel_mps2"] = 2.0
        v = verdict(prof, frame(dist=150.0, mu=0.30, grade=45.0))
        self.assertTrue(v["grade_derated_floor"])
        self.assertGreaterEqual(v["a_max_mps2"], 0.5)


if __name__ == "__main__":
    unittest.main()
