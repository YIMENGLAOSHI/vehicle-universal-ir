#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""tests/test_kernel.py — 快车道内核与仲裁（零依赖 unittest）。

核心场景（立项需求原文的机器化）：
  「前方有障碍物，不管什么交通工具都得停下」——物理裁决对三种底盘同构；
  「汽车是轮子的操作，飞机是螺旋桨的操作」——指令字段按底盘不同；
  「快系统无延迟，慢系统可延迟」——车道纪律由仲裁强制。
"""
import os
import sys
import time
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "kernel"))

from adapters import to_sensor_frame_ground_wheel, to_sensor_frame_rotorcraft  # noqa: E402
from arbiter import ArbiterError, build_command, check_command  # noqa: E402
from physics import KernelError, compute_verdict  # noqa: E402

TS = 1000

CAR = {"profile_id": "car", "chassis_type": "ground_wheel", "mass_kg": 1600,
       "max_speed_mps": 55.0, "max_decel_mps2": 7.0, "reaction_time_s": 0.3,
       "actuators": {"fields": ["brake_pct", "steer_deg"],
                     "envelope": {"brake_pct": {"min": 0, "max": 100},
                                  "steer_deg": {"min": -30, "max": 30}}},
       "sim_only": True}
TRUCK = {"profile_id": "truck", "chassis_type": "ground_wheel", "mass_kg": 12000,
         "max_speed_mps": 33.0, "max_decel_mps2": 5.0, "reaction_time_s": 0.5,
         "actuators": {"fields": ["brake_pct", "steer_deg"],
                       "envelope": {"brake_pct": {"min": 0, "max": 100},
                                    "steer_deg": {"min": -25, "max": 25}}},
         "sim_only": True}
DRONE = {"profile_id": "drone", "chassis_type": "rotorcraft", "mass_kg": 2.0,
         "max_speed_mps": 25.0, "max_decel_mps2": 3.0, "reaction_time_s": 0.1,
         "actuators": {"fields": ["pitch_deg", "climb_rate_mps"],
                       "envelope": {"pitch_deg": {"min": -25, "max": 25},
                                    "climb_rate_mps": {"min": -3, "max": 5}}},
         "sim_only": True}


def gw_frame(speed, dist, closing, mu=0.85, ts=TS):
    return to_sensor_frame_ground_wheel(
        {"speed_mps": speed, "accel_mps2": 0.0, "distance_m": dist,
         "closing_speed_mps": closing, "target_class": "static_barrier",
         "friction_mu": mu, "timestamp_ms": ts}, age_budget_ms=150)


def rc_frame(speed, dist, closing, ts=TS):
    return to_sensor_frame_rotorcraft(
        {"speed_mps": speed, "accel_mps2": 0.0, "distance_m": dist,
         "closing_speed_mps": closing, "target_class": "static_barrier",
         "altitude_m": 12.0, "timestamp_ms": ts}, age_budget_ms=150)


class TestDeterministic(unittest.TestCase):

    def test_verdict_bit_identical(self):
        f = gw_frame(25.0, 60.0, 25.0)
        a = compute_verdict(CAR, f)
        b = compute_verdict(CAR, f)
        self.assertEqual(a, b)               # 逐字段一致（含 verdict_id 哈希）

    def test_fast_lane_latency(self):
        """快车道是算术不是 token：1000 次裁决均值必须 < 1ms。"""
        f = gw_frame(25.0, 60.0, 25.0)
        t0 = time.perf_counter()
        for _ in range(1000):
            compute_verdict(CAR, f)
        avg_ms = (time.perf_counter() - t0) * 1000 / 1000
        self.assertLess(avg_ms, 1.0, "快车道均值 %.3f ms 超 1ms" % avg_ms)


class TestSameObstacleDifferentChassis(unittest.TestCase):

    def test_same_obstacle_universal_physics(self):
        """同一障碍（60m、闭速同速）：裁决结构同构，数值随底盘属性变。"""
        f_car = gw_frame(25.0, 60.0, 25.0)
        f_truck = gw_frame(25.0, 60.0, 25.0)
        f_drone = rc_frame(25.0, 60.0, 25.0)
        v_car = compute_verdict(CAR, f_car)
        v_truck = compute_verdict(TRUCK, f_truck)
        v_drone = compute_verdict(DRONE, f_drone)
        # 卡车制动差、反应长 => 停车距离更长
        self.assertGreater(v_truck["stopping_distance_m"],
                           v_car["stopping_distance_m"])
        # 旋翼减速最差 => 物理上撞得上
        self.assertLess(v_drone["margin_m"], v_car["margin_m"])
        self.assertEqual(v_drone["severity"], "collision_imminent")
        # 通用字段三份齐全（同一物理量纲）
        for v in (v_car, v_truck, v_drone):
            for k in ("stopping_distance_m", "margin_m", "severity",
                      "required_action_class", "no_llm"):
                self.assertIn(k, v)

    def test_commands_differ_by_chassis(self):
        """同一裁决类别 -> 不同底盘给出不同执行字段（轮 vs 桨）。"""
        f_car = gw_frame(25.0, 60.0, 25.0)
        v_car = compute_verdict(CAR, f_car)
        c_car = build_command(v_car, CAR)
        f_drone = rc_frame(25.0, 60.0, 25.0)
        v_drone = compute_verdict(DRONE, f_drone)
        c_drone = build_command(v_drone, DRONE)
        self.assertEqual(set(c_car["payload"]), {"brake_pct"})
        self.assertTrue(set(c_drone["payload"]) <= {"pitch_deg", "climb_rate_mps"})
        self.assertNotEqual(set(c_car["payload"]), set(c_drone["payload"]))

    def test_evade_upgrade_for_rotorcraft(self):
        """旋翼刹不住时仲裁允许显式升级为 evade（爬升+俯仰），轮式主刹车。"""
        f_drone = rc_frame(25.0, 60.0, 25.0)
        v = compute_verdict(DRONE, f_drone)
        c = build_command(v, DRONE, evade=True)
        self.assertEqual(c["payload"]["climb_rate_mps"], 5.0)


class TestArbiterDiscipline(unittest.TestCase):

    def test_slow_lane_cannot_actuate(self):
        """慢车道（LLM）带执行字段必须被拒——大模型永远不进控制链。"""
        f = gw_frame(25.0, 60.0, 25.0)
        v = compute_verdict(CAR, f)
        cmd = build_command(v, CAR, lane="slow_advice",
                            advisory_text="建议减速")
        ok, reasons = check_command(cmd, CAR, {v["verdict_id"]: v})
        self.assertTrue(ok)
        bad = dict(cmd)
        bad["payload"] = {"brake_pct": 55}   # 有人想让"建议"直接刹车
        ok2, reasons2 = check_command(bad, CAR, {v["verdict_id"]: v})
        self.assertFalse(ok2)
        self.assertTrue(any(r.startswith("SLOW1") for r in reasons2))

    def test_envelope_overflow_rejected(self):
        f = gw_frame(25.0, 60.0, 25.0)
        v = compute_verdict(CAR, f)
        cmd = build_command(v, CAR)
        cmd["payload"]["brake_pct"] = 150     # 超包络
        ok, reasons = check_command(cmd, CAR, {v["verdict_id"]: v})
        self.assertFalse(ok)
        self.assertTrue(any(r.startswith("ENV1") for r in reasons))

    def test_fast_lane_requires_kernel_provenance(self):
        cmd = {"command_id": "c", "verdict_ref": "urn:vehicle-ir:verdict:x",
               "chassis_type": "ground_wheel", "lane": "fast_override",
               "payload": {"brake_pct": 100}}
        fake = {"urn:vehicle-ir:verdict:x": {"computed_by": "llm", "no_llm": False,
                                             "chassis_type": "ground_wheel"}}
        ok, reasons = check_command(cmd, CAR, fake)
        self.assertFalse(ok)
        self.assertTrue(any(r.startswith("ARB1") for r in reasons))


class TestKernelRefusals(unittest.TestCase):

    def test_stale_frame_refused(self):
        f = gw_frame(25.0, 60.0, 25.0, ts=1000)
        with self.assertRaises(KernelError):
            compute_verdict(CAR, f, now_ms=1000 + 500)   # 超龄 500ms > 150ms

    def test_spec_impossible_decel_refused(self):
        """PHYS1(a)：档案超出物理可能（>1.4g）→ 拒裁决（规格错误）。"""
        bad = dict(CAR, max_decel_mps2=20.0)
        f = gw_frame(25.0, 60.0, 25.0, mu=0.85)
        with self.assertRaises(KernelError):
            compute_verdict(bad, f)

    def test_wet_road_clamps_capability(self):
        """PHYS1(b)：湿地 μ·g < 档案能力 → 钳制为 μ·g，**不拒裁决**。
        （run 前旧语义直接拒 —— demo_semantic 暴露：雨天不能没有裁决。）"""
        f = gw_frame(25.0, 60.0, 25.0, mu=0.49)
        v = compute_verdict(CAR, f)
        self.assertAlmostEqual(v["a_max_mps2"], round(0.49 * 9.81, 4), places=3)
        self.assertGreater(v["stopping_distance_m"], 25.0 ** 2 / (2 * 7.0))

    def test_chassis_mismatch_refused(self):
        f = rc_frame(25.0, 60.0, 25.0)
        with self.assertRaises(KernelError):
            compute_verdict(CAR, f)                      # 档案是轮式，快照是旋翼


if __name__ == "__main__":
    unittest.main()
