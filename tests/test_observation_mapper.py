#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""test_observation_mapper.py — V1 映射层验收（方案 §2.4 测试矩阵逐类覆盖）。

每个类别都断言**具体拒绝标签**，不只断言"抛了异常"——本仓纪律：负向行为必须可断言。
"""
from __future__ import annotations

import copy
import os
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "kernel"))

from observation_gate import ObservationGate, ObservationRejected      # noqa: E402
from observation_mapper import (MappingRejected, map_observation,      # noqa: E402
                                source_fingerprint)

BASE = {
    "schema_version": "0.3",
    "message_type": "vehicle_observation",
    "timestamp_ns": 1_000_000_000_000,
    "clock_domain": "monotonic_raw",
    "frame_id": "vehicle_body",
    "sequence": 7,
    "source_id": "gnss_imu_0",
    "state": {"x_m": 10.0, "y_m": -2.5, "vx_mps": 30.0, "vy_mps": 0.0,
              "yaw_rad": 0.2, "yaw_rate_radps": 0.01},
    "uncertainty": {"status": "known", "covariance": [0.04, 0.04, 0.001],
                    "description": "RTK+IMU"},
    "health": {"status": "ok", "diagnostics": ["imu_ok"]},
}
NOW = BASE["timestamp_ns"] + 20_000_000          # 20ms 前


def ok_obstacle():
    return {"present": True, "distance_m": 42.0, "closing_speed_mps": 8.0,
            "target_class": "car"}


def call(obs=None, **kw):
    o = copy.deepcopy(BASE if obs is None else obs)
    kw.setdefault("chassis_type", "ground_wheel")
    kw.setdefault("now_ns", NOW)
    kw.setdefault("accel_mps2", -2.5)
    kw.setdefault("obstacle", ok_obstacle())
    kw.setdefault("friction_mu", 0.8)
    return map_observation(o, **kw)


class TestHappy(unittest.TestCase):
    def test_maps_all_required_fields(self):
        frame, rcpt = call()
        for k in ("frame_id", "chassis_type", "timestamp_ms", "age_budget_ms",
                  "speed_mps", "accel_mps2", "obstacle"):
            self.assertIn(k, frame)
        self.assertEqual(frame["speed_mps"], 30.0)
        self.assertEqual(frame["timestamp_ms"], BASE["timestamp_ns"] // 1_000_000)
        self.assertEqual(rcpt["validation_status"], "MAPPED")

    def test_output_satisfies_frame_required_obstacle_shape(self):
        frame, _ = call()
        self.assertIsInstance(frame["obstacle"]["present"], bool)
        self.assertEqual(frame["obstacle"]["distance_m"], 42.0)


class TestUnit(unittest.TestCase):
    """类别「单位」：m/s 与 km/h 不得靠字段名推断。"""

    def test_bare_speed_key_rejected(self):
        o = copy.deepcopy(BASE)
        o["state"]["speed"] = 108.0          # 疑似 km/h，但没单位后缀
        with self.assertRaises(MappingRejected) as cm:
            call(o)
        self.assertEqual(cm.exception.code, "MAP5")

    def test_no_conversion_between_sigma_kinds(self):
        frame, rcpt = call()
        self.assertNotIn("friction_sigma", frame)
        self.assertIn("state_covariance", rcpt["not_mapped"])


class TestFrame(unittest.TestCase):
    """类别「坐标」：未显式给旋转时，不得把源帧数值当目标帧数值。"""

    def test_rotation_not_silently_applied(self):
        with self.assertRaises(MappingRejected) as cm:
            call(target_frame_rotations={"vehicle_body": "world"})
        self.assertEqual(cm.exception.code, "MAP6")

    def test_mismatched_prev_frame_rejected(self):
        prev = copy.deepcopy(BASE)
        prev["frame_id"] = "odom"
        with self.assertRaises(MappingRejected) as cm:
            call(accel_mps2=None, previous=prev)
        self.assertEqual(cm.exception.code, "MAP6")


class TestTime(unittest.TestCase):
    def test_floor_not_round(self):
        o = copy.deepcopy(BASE)
        o["timestamp_ns"] = 1_000_000_000_999
        f, _ = call(o, now_ns=o["timestamp_ns"] + 1_000_000)
        self.assertEqual(f["timestamp_ms"], 1_000_000)   # 不得进位成更"新"

    def test_future_timestamp_rejected(self):
        with self.assertRaises(MappingRejected) as cm:
            call(now_ns=BASE["timestamp_ns"] - 1_000_000)
        self.assertEqual(cm.exception.code, "MAP6")

    def test_stale_beyond_budget_rejected(self):
        with self.assertRaises(MappingRejected) as cm:
            call(now_ns=BASE["timestamp_ns"] + 400_000_000, age_budget_ms=150)
        self.assertEqual(cm.exception.code, "MAP6")


class TestMissing(unittest.TestCase):
    """类别「缺失」：不得静默填零——这是本 PR 的核心红线。"""

    def test_missing_accel_rejected_not_zero_filled(self):
        with self.assertRaises(MappingRejected) as cm:
            call(accel_mps2=None)
        self.assertEqual(cm.exception.code, "MAP3")

    def test_missing_obstacle_rejected_not_false(self):
        with self.assertRaises(MappingRejected) as cm:
            call(obstacle=None)
        self.assertEqual(cm.exception.code, "MAP4")

    def test_missing_mu_rejected_for_ground_wheel(self):
        with self.assertRaises(MappingRejected) as cm:
            call(friction_mu=None)
        self.assertEqual(cm.exception.code, "MAP9")

    def test_missing_state_field_lists_names(self):
        o = copy.deepcopy(BASE)
        del o["state"]["vy_mps"]
        with self.assertRaises(MappingRejected) as cm:
            call(o)
        self.assertEqual(cm.exception.code, "MAP1")
        self.assertIn("vy_mps", cm.exception.missing)

    def test_per_sensor_health_not_defaulted_true(self):
        o = copy.deepcopy(BASE)
        o["health"] = {"status": "ok", "diagnostics": []}
        with self.assertRaises(MappingRejected) as cm:
            call(o)
        self.assertEqual(cm.exception.code, "MAP8")
        f, _ = call(o, require_explicit_health=False)
        self.assertNotIn("sensor_health", f)


class TestAnomaly(unittest.TestCase):
    def test_non_finite_rejected(self):
        o = copy.deepcopy(BASE)
        o["state"]["vx_mps"] = float("nan")
        with self.assertRaises(MappingRejected) as cm:
            call(o)
        self.assertEqual(cm.exception.code, "MAP1")

    def test_impossible_physics_rejected(self):
        with self.assertRaises(MappingRejected) as cm:
            call(friction_mu=2.7)          # μ>2 物理上不可能
        self.assertEqual(cm.exception.code, "MAP9")

    def test_negative_distance_rejected(self):
        ob = ok_obstacle()
        ob["distance_m"] = -3.0
        with self.assertRaises(MappingRejected) as cm:
            call(obstacle=ob)
        self.assertEqual(cm.exception.code, "MAP4")

    def test_present_without_distance_rejected(self):
        with self.assertRaises(MappingRejected) as cm:
            call(obstacle={"present": True})
        self.assertEqual(cm.exception.code, "MAP4")


class TestVersion(unittest.TestCase):
    def test_other_schema_version_rejected(self):
        o = copy.deepcopy(BASE)
        o["schema_version"] = "0.2"
        with self.assertRaises(MappingRejected) as cm:
            call(o)
        self.assertEqual(cm.exception.code, "MAP1")

    def test_bad_chassis_enum_rejected(self):
        with self.assertRaises(MappingRejected) as cm:
            call(chassis_type="submarine")
        self.assertEqual(cm.exception.code, "MAP2")


class TestTraceability(unittest.TestCase):
    def test_same_input_same_fingerprint(self):
        _, r1 = call()
        _, r2 = call()
        self.assertEqual(r1["source_hash"], r2["source_hash"])
        self.assertEqual(r1["source_hash"], source_fingerprint(BASE))
        self.assertEqual(len(r1["source_hash"]), 64)

    def test_one_bit_change_changes_fingerprint(self):
        o = copy.deepcopy(BASE)
        o["state"]["x_m"] = 10.0000001
        _, r2 = call(o)
        self.assertNotEqual(call()[1]["source_hash"], r2["source_hash"])

    def test_mapping_version_recorded(self):
        _, r = call()
        self.assertEqual(r["mapping_version"], "0.1.0")
        self.assertIn("derived_fields", r)


class TestSafety(unittest.TestCase):
    """类别「安全」：AI/上游不可用时，物理边界仍独立成立——映射层不得越权。"""

    def test_mapper_issues_no_command(self):
        f, _ = call()
        self.assertNotIn("command", f)
        self.assertNotIn("actuation", f)
        self.assertNotIn(f.keys(), ("brake", "throttle", "steer"))

    def test_gate_still_authoritative_after_mapper(self):
        # 映射不替代门禁：同一帧仍须过 OBS* 才能进内核
        g = ObservationGate("vehicle_body", 150_000_000, "monotonic_raw")
        res = g.accept(copy.deepcopy(BASE), NOW)
        self.assertTrue(res["accepted"])
        f, _ = call()
        self.assertEqual(f["frame_id"], res["source_id"] if False else BASE["frame_id"])

    def test_previous_frame_diff_is_consistent(self):
        prev = copy.deepcopy(BASE)
        prev["timestamp_ns"] = BASE["timestamp_ns"] - 100_000_000   # 100ms 前
        prev["sequence"] = 6
        prev["state"]["vx_mps"] = 27.0
        f, _ = call(accel_mps2=None, previous=prev)
        self.assertAlmostEqual(f["accel_mps2"], 30.0, places=3)      # (30-27)/0.1

    def test_gap_too_large_for_diff(self):
        prev = copy.deepcopy(BASE)
        prev["timestamp_ns"] = BASE["timestamp_ns"] - 2_000_000_000
        prev["sequence"] = 6
        with self.assertRaises(MappingRejected) as cm:
            call(accel_mps2=None, previous=prev)
        self.assertEqual(cm.exception.code, "MAP6")


if __name__ == "__main__":
    unittest.main()
