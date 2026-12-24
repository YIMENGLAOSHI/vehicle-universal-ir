#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""tests/test_chassis_ext.py — 摩托/固定翼/潜艇 的新底盘门禁。"""
import os
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "kernel"))

from adapters import to_sensor_frame_ground_wheel  # noqa: E402
from adapters_ext import (FIXED_WING, MOTORCYCLE, SUBMARINE,  # noqa: E402
                          to_sensor_frame_fixed_wing, to_sensor_frame_marine)
from physics import KernelError, compute_verdict  # noqa: E402
from arbiter import build_command  # noqa: E402

TS = 1000


class TestMotorcycle(unittest.TestCase):

    def test_verdict_and_command(self):
        f = to_sensor_frame_ground_wheel(
            {"speed_mps": 20.0, "distance_m": 30.0, "closing_speed_mps": 20.0,
             "friction_mu": 0.8, "timestamp_ms": TS})
        v = compute_verdict(MOTORCYCLE, f)
        c = build_command(v, MOTORCYCLE)
        self.assertIn("brake_pct", c["payload"])
        self.assertNotIn("lean_deg", c["payload"])   # 直线急刹不压弯

    def test_wet_clamps_and_spec_impossible_refused(self):
        """PHYS1 两段语义：μ·g < 能力 → 钳制；>1.4g → 拒（规格错误）。"""
        wet = dict(MOTORCYCLE, max_decel_mps2=10.0)   # μ=0.8 → 钳到 7.848
        f = to_sensor_frame_ground_wheel(
            {"speed_mps": 20.0, "distance_m": 30.0, "closing_speed_mps": 20.0,
             "friction_mu": 0.8, "timestamp_ms": TS})
        v = compute_verdict(wet, f)
        self.assertAlmostEqual(v["a_max_mps2"], round(0.8 * 9.81, 4), places=3)
        bad = dict(MOTORCYCLE, max_decel_mps2=20.0)   # >1.4g → 拒
        with self.assertRaises(KernelError):
            compute_verdict(bad, f)


class TestFixedWing(unittest.TestCase):

    def test_airborne_mu_rejected(self):
        with self.assertRaises(KernelError):
            to_sensor_frame_fixed_wing(
                {"speed_mps": 55.0, "distance_m": 500.0, "closing_speed_mps": 55.0,
                 "airborne": True, "friction_mu": 0.7, "timestamp_ms": TS})

    def test_airborne_verdict_low_decel(self):
        f = to_sensor_frame_fixed_wing(
            {"speed_mps": 55.0, "distance_m": 500.0, "closing_speed_mps": 55.0,
             "airborne": True, "altitude_m": 300.0, "timestamp_ms": TS})
        v = compute_verdict(FIXED_WING, f)
        self.assertEqual(v["a_max_mps2"], 1.5)
        # 55²/(2*1.5)+55*0.6 ≈ 1039m > 500m → 物理上撞得上，必须规避而非"刹停"
        self.assertEqual(v["severity"], "collision_imminent")
        c = build_command(v, FIXED_WING, evade=True)
        self.assertIn("pitch_deg", c["payload"])
        self.assertGreater(c["payload"]["climb_rate_mps"], 0)


class TestSubmarine(unittest.TestCase):

    def test_depth_required(self):
        with self.assertRaises(KernelError):
            to_sensor_frame_marine(
                {"speed_mps": 5.0, "distance_m": 40.0, "closing_speed_mps": 5.0,
                 "timestamp_ms": TS})

    def test_negative_depth_rejected(self):
        with self.assertRaises(KernelError):
            to_sensor_frame_marine(
                {"speed_mps": 5.0, "distance_m": 40.0, "closing_speed_mps": 5.0,
                 "depth_m": -10, "timestamp_ms": TS})

    def test_verdict_and_command(self):
        f = to_sensor_frame_marine(
            {"speed_mps": 5.0, "distance_m": 20.0, "closing_speed_mps": 5.0,
             "depth_m": 30, "timestamp_ms": TS})
        v = compute_verdict(SUBMARINE, f)
        # 5²/(2*0.5)+5*0.8 = 29m > 20m → 物理撞得上
        self.assertEqual(v["severity"], "collision_imminent")
        c = build_command(v, SUBMARINE, evade=True)
        self.assertTrue(set(c["payload"]) <= {"ballast_pct", "pitch_deg",
                                              "reverse_thrust_pct"})


if __name__ == "__main__":
    unittest.main()
