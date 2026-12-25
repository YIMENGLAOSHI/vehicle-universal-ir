# -*- coding: utf-8 -*-
"""test_decel_normalization.py — v0.2 档位归一回归锁。

钉两件事：
  1. 同一动作档在不同底盘上给出同一 a_target/a_max 分数（cmd.a_target_frac）；
  2. 制动类执行量 = 分数 × 执行器包络上限（轮式 decel=40、潜艇 decel=40——
     此前潜艇给满倒车 100，与轮式 40% 不可比，属 v0.2 归一修复的行为变更）。

拆项即挂（手动变异验证过）：
  - 把 marine 的 decel 改回满倒车（100）→ test_marine_decel_no_longer_full 失败；
  - 从 cmd 里去掉 a_target_frac → 跨底盘可比性断言失败。
"""
import sys, os, unittest
sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(
    os.path.abspath(__file__))), "kernel"))
import arbiter as AR
import profiles as PR
import physics as PH


def _verdict(action, severity="watch", chassis="ground_wheel"):
    return {"verdict_id": "urn:vehicle-ir:verdict:test-0001",
            "chassis_type": chassis,
            "required_action_class": action, "severity": severity}


def _cmd(chassis, action, profile_key, evade=False, severity="watch"):
    v = _verdict(action, severity=severity, chassis=chassis)
    return AR.build_command(v, PR.PROFILES[profile_key],
                            lane="fast_override", evade=evade)


class TierNormalization(unittest.TestCase):

    def test_same_action_same_fraction_across_chassis(self):
        """同名档位跨底盘必须同分数：decel=0.4、stop=1.0（档位表是唯一口径）。"""
        for action, want in (("decel", 0.4), ("stop", 1.0)):
            fr = {}
            for chassis, pk in (("ground_wheel", "car"), ("marine", "submarine"),
                                ("rotorcraft", "drone"), ("fixed_wing", "fixed_wing")):
                fr[chassis] = _cmd(chassis, action, pk)["a_target_frac"]
            self.assertEqual(set(fr.values()), {want},
                             "%s 档分数跨底盘不一致: %s" % (action, fr))

    def test_wheel_decel_is_40_percent(self):
        """轮式 decel 维持 40% 制动（归一前的正确侧不能被顺手改坏）。"""
        self.assertEqual(_cmd("ground_wheel", "decel", "car")["payload"]["brake_pct"], 40)

    def test_marine_decel_no_longer_full_reverse(self):
        """行为变更锁：潜艇 decel 必须是 40% 倒车，不再是满倒车（满倒车是 stop 档的事）。"""
        decel = _cmd("marine", "decel", "submarine")
        stop = _cmd("marine", "stop", "submarine")
        self.assertEqual(decel["payload"]["reverse_thrust_pct"], 40, decel["payload"])
        self.assertEqual(stop["payload"]["reverse_thrust_pct"], 100, stop["payload"])
        self.assertLess(decel["a_target_frac"], stop["a_target_frac"])

    def test_payload_fraction_matches_envelope(self):
        """执行量 = 分数 × 包络上限（对 brake_pct / reverse_thrust_pct 两个制动执行器）。"""
        cases = (("ground_wheel", "car", "brake_pct"),
                 ("marine", "submarine", "reverse_thrust_pct"))
        for chassis, pk, field in cases:
            env = PR.PROFILES[pk]["actuators"]["envelope"][field]
            for action in ("decel", "stop"):
                cmd = _cmd(chassis, action, pk)
                self.assertAlmostEqual(
                    cmd["payload"][field], AR.TIER_A_FRAC[action] * env["max"],
                    places=1, msg="%s/%s: %s=%s 期望 %s×%s" % (
                        chassis, action, field, cmd["payload"].get(field),
                        AR.TIER_A_FRAC[action], env["max"]))

    def test_evade_fraction_is_brake_component_only(self):
        """evade=0.6 只指制动分量；evade 只在 collision_imminent 时生效，否则保持 stop。"""
        cmd = _cmd("ground_wheel", "stop", "car", evade=True,
                   severity="collision_imminent")
        self.assertEqual(cmd["a_target_frac"], 0.6)
        cmd2 = _cmd("ground_wheel", "stop", "car", evade=False,
                    severity="collision_imminent")
        self.assertEqual(cmd2["a_target_frac"], 1.0)

    def test_slow_lane_fraction_is_zero_with_empty_payload(self):
        """慢车道建议不带执行量，分数字段按 maintain=0 记（审计可比）。"""
        v = _verdict("maintain")
        cmd = AR.build_command(v, PR.PROFILES["car"], lane="slow_advice")
        self.assertEqual(cmd["a_target_frac"], 0.0)
        self.assertEqual(cmd["payload"], {})

    def test_command_still_passes_arbiter_disciplines(self):
        """新增 a_target_frac 后四条纪律照常放行（出处完备的指令不受影响）。"""
        v = {"verdict_id": "urn:vehicle-ir:verdict:test-0002",
             "chassis_type": "ground_wheel", "computed_by": "deterministic_kernel",
             "no_llm": True, "severity": "watch", "required_action_class": "decel"}
        cmd = AR.build_command(v, PR.PROFILES["car"], lane="fast_override")
        ok, reasons = AR.check_command(cmd, PR.PROFILES["car"],
                                        {v["verdict_id"]: v})
        self.assertTrue(ok, reasons)

    def test_physics_decoupling_note(self):
        """档位分数是仲裁口径；内核物理仍只认 a_max（PHYS1）——两层不互相代入。"""
        frame = {"frame_id": "f1", "chassis_type": "ground_wheel",
                 "speed_mps": 20.0, "distance_m": 100.0, "closing_speed_mps": 0,
                 "friction_mu": 0.85, "timestamp_ms": 0, "age_budget_ms": 150,
                 "depth_m": None}
        v = PH.compute_verdict(PR.PROFILES["car"], frame)
        self.assertAlmostEqual(v["a_max_mps2"], 7.0, places=3)
        # 仲裁的 0.4 只是档位目标，不影响内核算出的刹停距离
        self.assertAlmostEqual(v["stopping_distance_m"], 400.0 / 14.0 + 20.0 * 0.3,
                               places=2)


if __name__ == "__main__":
    unittest.main()
