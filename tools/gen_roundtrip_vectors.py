#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""gen_roundtrip_vectors.py — 生成/扩写 conformance/roundtrip_vectors.json。

为什么脚本生成而不是手写：线格式向量的 wire 字节必须与编码器**逐位一致**，
手写十六进制迟早和实现漂移（这正是"黄金向量"要防的事）。

幂等：每次从现有 input 规格重算 wire，再并入新增底盘规格。
"""
from __future__ import annotations

import json
import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "kernel"))

from adapters_out import (encode_can, encode_mavlink, pack_attitude,  # noqa: E402
                          pack_brake, pack_thrust)

PATH = os.path.join(ROOT, "conformance", "roundtrip_vectors.json")
CAN_BASE_FW = 0x18FB0002          # 潜艇（本仓自定义，未登记 DBC）
CAN_BASE_WHEEL = 0x18FA0001       # 轮式/摩托
MAV = 8100

# 新增规格：固定翼走 MAVLink，潜艇走 CAN-FD
NEW = [
    {"id": "rt-can-sub-full-reverse", "kind": "can", "chassis": "marine",
     "pack": ("thrust", (100, 0, 0.0)), "note": "倒车满推、压载不动"},
    {"id": "rt-can-sub-reverse-emergency", "kind": "can", "chassis": "marine",
     "pack": ("thrust", (100, 100, -20.0)), "note": "迫近：倒车+满压载+最大下潜纵倾"},
    {"id": "rt-can-sub-gentle", "kind": "can", "chassis": "marine",
     "pack": ("thrust", (40, 25, 5.5)), "note": "常规减速，定点纵倾 5.5°"},
    {"id": "rt-can-sub-zero", "kind": "can", "chassis": "marine",
     "pack": ("thrust", (0, 0, 0.0)), "note": "零指令也要能逐字节还原（不假设省略）"},
    {"id": "rt-mav-fw-climb-away", "kind": "mavlink", "chassis": "fixed_wing",
     "pack": ("attitude", (15.0, 8.0)), "seq": 0, "note": "爬升规避"},
    {"id": "rt-mav-fw-hard-stop", "kind": "mavlink", "chassis": "fixed_wing",
     "pack": ("attitude", (-15.0, -5.0)), "seq": 7, "note": "减推+俯冲（空中无“刹停”）"},
    {"id": "rt-mav-fw-land", "kind": "mavlink", "chassis": "fixed_wing",
     "pack": ("attitude", (0.0, -3.2)), "seq": 200, "note": "seq 边界：200"},
    {"id": "rt-mav-fw-tiny", "kind": "mavlink", "chassis": "fixed_wing",
     "pack": ("attitude", (0.1, 0.1)), "seq": 255, "note": "seq 上界 255，小量不丢精度"},
]


def main():
    vecs = json.load(open(PATH, encoding="utf-8"))
    # 既有 16 条补 chassis 标注（按 payload 语义归类，不改任何字节）
    for v in vecs:
        v.setdefault("chassis", "rotorcraft" if v["kind"] == "mavlink" else "ground_wheel")
    by_id = {v["id"]: v for v in vecs}

    for spec in NEW:
        if spec["kind"] == "can":
            kind_name, args = spec["pack"]
            data = pack_thrust(*args) if kind_name == "thrust" else pack_brake(*args)
            cid = CAN_BASE_FW if spec["chassis"] == "marine" else CAN_BASE_WHEEL
            wire = encode_can(cid, data)
            entry = {"id": spec["id"], "kind": "can", "chassis": spec["chassis"],
                     "input": {"command_id": cid, "data_hex": data.hex()},
                     "wire": wire, "note": spec["note"]}
        else:
            pitch, climb = spec["pack"][1]
            pl = pack_attitude(pitch, climb)
            frame = encode_mavlink(MAV, pl, seq=spec["seq"], sysid=1, compid=1)
            entry = {"id": spec["id"], "kind": "mavlink", "chassis": spec["chassis"],
                     "input": {"msgid": MAV, "payload_hex": pl.hex(),
                               "seq": spec["seq"]},
                     "wire_hex": frame.hex(), "note": spec["note"]}
        by_id[entry["id"]] = entry

    out = sorted(by_id.values(), key=lambda v: (v["kind"], v["chassis"], v["id"]))
    json.dump(out, open(PATH, "w", encoding="utf-8"), ensure_ascii=False, indent=1)
    open(PATH, "a", encoding="utf-8").write("\n")
    print("   向量总数 = %d" % len(out))
    for ch in ("ground_wheel", "rotorcraft", "marine", "fixed_wing"):
        print("     %-13s %d 条：%s" % (ch, sum(1 for v in out if v["chassis"] == ch),
                                        sorted({v["kind"] for v in out
                                                if v["chassis"] == ch})))


if __name__ == "__main__":
    main()
