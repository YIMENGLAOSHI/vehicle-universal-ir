#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""tests/test_adapters_out.py — 线格式往返 + 篡改拒绝（零依赖 unittest）。"""
import json
import os
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "kernel"))

from adapters_out import (decode_can, decode_mavlink, encode_can,  # noqa: E402
                          encode_mavlink, pack_attitude, unpack_attitude)

VECTORS = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "conformance", "roundtrip_vectors.json")


class TestRoundtrip(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        cls.vecs = json.load(open(VECTORS, encoding="utf-8"))

    def test_sixteen_vectors_exist(self):
        self.assertEqual(len(self.vecs), 16)
        kinds = {v["kind"] for v in self.vecs}
        self.assertEqual(kinds, {"can", "mavlink"})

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
