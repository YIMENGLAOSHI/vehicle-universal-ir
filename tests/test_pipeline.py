#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""tests/test_pipeline.py — 实时输入管道的验收测试（零第三方依赖）。

覆盖四件事：
  1. 五类底盘走完整链路后，frame/verdict/command **全部过 JSON Schema 与语义规则**；
  2. 线格式逐字节往返（轮式/摩托/潜艇 CAN，旋翼/固定翼 MAVLink）；
  3. 负向对照：包络越界、字段越权、出处伪造、慢车道带执行字段 —— 必须被拒；
  4. 复现性：同输入同裁决 ID、同线上字节（投资人可拿回执复算）。
"""
import json
import os
import sys
import unittest

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "kernel"))
sys.path.insert(0, os.path.join(ROOT, "tools"))

import arbiter                      # noqa: E402
import physics                      # noqa: E402
import pipeline as P                # noqa: E402
import profiles as PR               # noqa: E402
from vehicle_check import Validator, load_schema, semantic  # noqa: E402

TS = 1000


def case(profile, **over):
    raw = {"timestamp_ms": TS}
    defaults = {
        "car": {"speed_kmh": 72, "distance_m": 30, "closing_speed_mps": 0,
                "friction_mu": 0.85},
        "truck": {"speed_kmh": 90, "distance_m": 80, "closing_speed_mps": 0,
                  "friction_mu": 0.7},
        "motorcycle": {"speed_kmh": 54, "distance_m": 20, "closing_speed_mps": 0,
                       "friction_mu": 0.85},
        "drone": {"speed_mps": 12, "distance_m": 9, "closing_speed_mps": 4,
                  "altitude_m": 40},
        "fixed_wing": {"speed_mps": 55, "distance_m": 900, "closing_speed_mps": 30,
                       "airborne": True, "altitude_m": 300},
        "submarine": {"speed_mps": 5, "distance_m": 40, "closing_speed_mps": 2,
                      "depth_m": 60},
    }[profile]
    # 先默认后覆盖：顺序写反会让用例里的 raw 全部被默认值吃掉（曾致 5 条假失败）
    raw.update(defaults)
    raw.update(over.pop("raw", {}))
    return P.decide(profile, raw, **over)


class TestSchemaConformance(unittest.TestCase):
    """管道产物必须逐份过 schema——不是“看起来对”。"""

    def test_all_chassis_outputs_valid(self):
        for prof in sorted(PR.PROFILES):
            res = case(prof)
            for kind, obj in (("frame", res["frame"]),
                              ("verdict", res["verdict"]),
                              ("command", res["command"])):
                errs = Validator().validate(obj, load_schema(kind)) + semantic(kind, obj)
                self.assertEqual([], errs, "%s/%s 未过 schema: %s" % (prof, kind, errs[:2]))

    def test_marine_depth_field_not_abusing_altitude(self):
        """回归锁：深度走独立 depth_m，altitude_m 保持 null（曾经的 -depth 挪用违反 schema）。"""
        fr = case("submarine")["frame"]
        self.assertEqual(60, fr["depth_m"])
        self.assertIsNone(fr["altitude_m"])
        # 同时给两者 → 拒绝（符号约定相反，混填必出错）
        bad = P.decide_tolerant("submarine", {"speed_mps": 5, "distance_m": 40,
                                              "depth_m": 30, "altitude_m": 10,
                                              "timestamp_ms": TS})
        self.assertTrue(bad.get("rejected"))
        self.assertIn("ADP3", bad["reason"])

    def test_no_llm_in_fast_lane(self):
        for prof in sorted(PR.PROFILES):
            v = case(prof)["verdict"]
            self.assertEqual("deterministic_kernel", v["computed_by"])
            self.assertTrue(v["no_llm"], "%s 裁决出处不是确定性内核" % prof)

    def test_profiles_are_sim_only(self):
        for key, p in PR.PROFILES.items():
            self.assertTrue(p["sim_only"], "%s 档案不得声称已上真车" % key)


class TestWireRoundtrip(unittest.TestCase):

    def test_can_chassis_roundtrip(self):
        for prof in ("car", "truck", "motorcycle", "submarine"):
            res = case(prof)
            self.assertEqual("can-fd", res["wire"]["format"], prof)
            self.assertTrue(res["wire"]["roundtrip_ok"], prof)
            desc = res["wire"]["descriptor"]
            cid, data = P.adapters_out.decode_can(desc)
            self.assertEqual(desc["data_hex"], data.hex())
            self.assertEqual(desc["dlc"], len(data))

    def test_mavlink_chassis_roundtrip(self):
        for prof in ("drone", "fixed_wing"):
            res = case(prof)
            self.assertEqual("mavlink-v2", res["wire"]["format"], prof)
            mid, pl = P.adapters_out.decode_mavlink(
                bytes.fromhex(res["wire"]["frame_hex"]))
            self.assertEqual(8100, mid)
            self.assertTrue(res["wire"]["roundtrip_ok"])

    def test_mavlink_tamper_rejected(self):
        res = case("drone")
        frame = bytearray(bytes.fromhex(res["wire"]["frame_hex"]))
        frame[11] ^= 0x02                       # 改 payload 一字节
        with self.assertRaises(ValueError):
            P.adapters_out.decode_mavlink(bytes(frame))

    def test_no_wire_when_no_payload(self):
        self.assertEqual("none", case("car", lane="slow_advice")["wire"]["format"])
        self.assertEqual("none", case("car", raw={"distance_m": 500})["wire"]["format"])


class TestArbiterNegative(unittest.TestCase):
    """闸门必须能自证活着：以下四种越权必须被拒。"""

    def setUp(self):
        self.res = case("car")
        self.verdicts = {self.res["verdict"]["verdict_id"]: self.res["verdict"]}
        self.profile = PR.PROFILES["car"]

    def _check(self, cmd):
        return arbiter.check_command(cmd, self.profile, self.verdicts)

    def test_envelope_violation_rejected(self):
        cmd = dict(self.res["command"], payload={"brake_pct": 140})
        ok, reasons = self._check(cmd)
        self.assertFalse(ok)
        self.assertIn("ENV1", reasons[0])

    def test_field_not_whitelisted_rejected(self):
        cmd = dict(self.res["command"], payload={"laser_pct": 50})
        ok, reasons = self._check(cmd)
        self.assertFalse(ok)
        self.assertIn("ARB2", reasons[0])

    def test_missing_verdict_ref_rejected(self):
        cmd = dict(self.res["command"],
                   verdict_ref="urn:vehicle-ir:verdict:0000000000000000")
        ok, reasons = self._check(cmd)
        self.assertFalse(ok)
        self.assertIn("ARB1", reasons[0])

    def test_slow_lane_with_payload_rejected(self):
        cmd = dict(self.res["command"], lane="slow_advice", payload={"brake_pct": 10})
        ok, reasons = self._check(cmd)
        self.assertFalse(ok)
        self.assertIn("SLOW1", reasons[0])


class TestPhysicsGuards(unittest.TestCase):

    def test_stale_frame_rejected(self):
        res = P.decide_tolerant("car", {"speed_kmh": 72, "distance_m": 30,
                                        "friction_mu": 0.85, "timestamp_ms": 1000},
                                now_ms=2000)
        self.assertTrue(res.get("rejected"))
        self.assertIn("AGE1", res["reason"])

    def test_wet_clamps_not_rejects(self):
        """雨天必须有裁决：μ 低到 0.15 也只是钳制 a_max，不许拒裁。"""
        dry = case("car", raw={"friction_mu": 0.9})
        wet = case("car", raw={"friction_mu": 0.15})
        self.assertNotIn(True, [dry.get("rejected"), wet.get("rejected")])
        self.assertGreater(wet["verdict"]["stopping_distance_m"],
                           dry["verdict"]["stopping_distance_m"])
        self.assertLessEqual(wet["verdict"]["a_max_mps2"], 0.15 * physics.G * 1.0001)

    def test_severity_monotone_with_distance(self):
        sevs = [case("car", raw={"distance_m": d})["verdict"]["severity"]
                for d in (500, 60, 40, 20)]
        ranks = [physics.SEVERITY_LADDER.index(s) for s in sevs]
        # 距离递减 ⇒ 严重度秩必须递增（不降）
        self.assertEqual(sorted(ranks), ranks,
                         "距离越近严重度必须单调不降：%s" % sevs)
        self.assertGreater(ranks[-1], ranks[0], "两端必须真的拉开")

    def test_chassis_mismatch_rejected(self):
        fr = P.to_frame("rotorcraft", {"speed_mps": 10, "altitude_m": 20,
                                       "timestamp_ms": TS})
        with self.assertRaises(physics.KernelError) as cm:
            physics.compute_verdict(PR.PROFILES["car"], fr)
        self.assertIn("K1", str(cm.exception))


class TestDeterminism(unittest.TestCase):

    def test_replay_identical(self):
        a = case("fixed_wing")
        b = case("fixed_wing")
        self.assertEqual(a["verdict"]["verdict_id"], b["verdict"]["verdict_id"])
        self.assertEqual(json.dumps(a["wire"], sort_keys=True),
                         json.dumps(b["wire"], sort_keys=True))
        self.assertEqual(a["explain"], b["explain"])

    def test_distinct_inputs_distinct_ids(self):
        self.assertNotEqual(case("car")["verdict"]["verdict_id"],
                            case("car", raw={"distance_m": 40})["verdict"]["verdict_id"])

    def test_explain_mentions_physics_numbers(self):
        txt = case("truck")["explain"]
        self.assertIn("余量", txt)
        self.assertIn("判定", txt)


if __name__ == "__main__":
    unittest.main()
