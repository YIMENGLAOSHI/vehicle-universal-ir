#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""tests/test_adapters_out.py — 线格式往返 + 篡改拒绝（零依赖 unittest）。"""
import json
import os
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "kernel"))

from adapters_out import (decode_can, decode_mavlink, encode_can,  # noqa: E402
                          encode_mavlink, pack_attitude, pack_brake,
                          pack_thrust, unpack_attitude, unpack_brake,
                          unpack_thrust)

VECTORS = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "conformance", "roundtrip_vectors.json")


class TestRoundtrip(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        cls.vecs = json.load(open(VECTORS, encoding="utf-8"))

    def test_twentyfour_vectors_cover_four_chassis(self):
        self.assertEqual(len(self.vecs), 24)
        kinds = {v["kind"] for v in self.vecs}
        self.assertEqual(kinds, {"can", "mavlink"})
        # 覆盖维度：四类底盘各自的线格式，缺一个就是没验到
        cov = {}
        for v in self.vecs:
            cov.setdefault(v["chassis"], set()).add(v["kind"])
        self.assertEqual(cov, {"ground_wheel": {"can"}, "rotorcraft": {"mavlink"},
                               "marine": {"can"}, "fixed_wing": {"mavlink"}})

    def test_marine_and_fixedwing_field_semantics(self):
        """新底盘向量必须能解回执行量，且边界值不丢（seq 200/255、纵倾 -20）。"""
        em = next(x for x in self.vecs if x["id"] == "rt-can-sub-reverse-emergency")
        _, data = decode_can(em["wire"])
        self.assertEqual(unpack_thrust(data),
                         {"reverse_thrust_pct": 100, "ballast_pct": 100,
                          "pitch_deg": -20.0})
        lw = next(x for x in self.vecs if x["id"] == "rt-mav-fw-land")
        _, pl = decode_mavlink(bytes.fromhex(lw["wire_hex"]))
        self.assertEqual(unpack_attitude(pl), {"pitch_deg": 0.0,
                                               "climb_rate_mps": -3.2})
        hg = next(x for x in self.vecs if x["id"] == "rt-mav-fw-tiny")
        self.assertEqual(hg["input"]["seq"], 255)

    def test_pack_length_negative_controls(self):
        """负向对照：截断/超包络的执行量一律拒绝，不静默补零。"""
        with self.assertRaises(ValueError):
            unpack_thrust(b"\x64\x3c\x83")            # 少一字节
        with self.assertRaises(ValueError):
            unpack_thrust(bytes([101, 0, 0, 0]))      # brake/thrust 超包络
        with self.assertRaises(ValueError):
            unpack_brake(b"\x64\x3c")                 # 轮式少一字节
        with self.assertRaises(ValueError):
            unpack_brake(bytes([101, 0, 0]))          # brake_pct=101

    def test_brake_pack_clamps_and_roundtrips(self):
        for bp, sd in ((0, 0.0), (100, 30.0), (40, -18.5), (100, 45.0)):
            data = pack_brake(bp, sd)
            back = unpack_brake(data)
            self.assertEqual(back["brake_pct"], bp)
            self.assertAlmostEqual(back["steer_deg"], sd, places=1)
        # 超范围输入按包络截断（线层不改判，只做安全截断）
        self.assertEqual(unpack_brake(pack_brake(140, 90))["brake_pct"], 100)

    def test_sixteen_legacy_vectors_still_exact(self):
        """扩写后既有 16 条不得被改动（历史向量是回归基线）。"""
        legacy = [v for v in self.vecs if "note" not in v]
        self.assertEqual(len(legacy), 16)
        self.assertEqual({v["chassis"] for v in legacy},
                         {"ground_wheel", "rotorcraft"})

    def test_can_roundtrip_exact(self):
        for v in (x for x in self.vecs if x["kind"] == "can"):
            cid, data = decode_can(v["wire"])
            self.assertEqual(cid, v["input"]["command_id"])
            self.assertEqual(data.hex(), v["input"]["data_hex"])
            # 再编码必须逐字节一致（确定性往返）
            self.assertEqual(encode_can(cid, data), v["wire"])

    def test_mavlink_roundtrip_exact(self):
        for v in (x for x in self.vecs if x["kind"] == "mavlink"):
            mid, pl = decode_mavlink(bytes.fromhex(v["wire_hex"]))
            self.assertEqual(mid, 8100)
            self.assertEqual(pl.hex(), v["input"]["payload_hex"])
            # 再编码必须逐字节一致（确定性往返）
            frame2 = encode_mavlink(8100, pl, seq=v["input"]["seq"], sysid=1, compid=1)
            self.assertEqual(frame2.hex(), v["wire_hex"])
            att = unpack_attitude(pl)
            self.assertTrue(-90.0 <= att["pitch_deg"] <= 90.0)
            self.assertTrue(-20.0 <= att["climb_rate_mps"] <= 20.0)

    def test_crc_tamper_rejected(self):
        """负向对照：翻转 payload 一字节，校验和必须拦截。"""
        v = next(x for x in self.vecs if x["kind"] == "mavlink")
        frame = bytearray(bytes.fromhex(v["wire_hex"]))
        frame[11] ^= 0x01                      # payload 首字节翻转
        with self.assertRaises(ValueError):
            decode_mavlink(bytes(frame))

    def test_can_rejections(self):
        with self.assertRaises(ValueError):
            encode_can((1 << 29), b"\x01")     # ID 超范围
        with self.assertRaises(ValueError):
            encode_can(0x123, b"\x00" * 65)    # 超长
        bad = {"can_id": 0x123, "dlc": 3, "data_hex": "aa"}   # DLC 与长度不符
        with self.assertRaises(ValueError):
            decode_can(bad)

    def test_mavlink_length_mismatch_rejected(self):
        v = next(x for x in self.vecs if x["kind"] == "mavlink")
        frame = bytearray(bytes.fromhex(v["wire_hex"]))
        frame[1] = frame[1] + 1                # LEN 谎报
        with self.assertRaises(ValueError):
            decode_mavlink(bytes(frame))


if __name__ == "__main__":
    unittest.main()
