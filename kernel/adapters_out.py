#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""adapters_out.py — 输出适配器的线格式层（指令 → 线上字节 → 回来，必须零漂移）。

诚实边界（勿删）：
  * CAN：本仓产出的是 **CAN 帧描述符**（29-bit 扩展 ID + DLC + 数据字节），
    即 SocketCAN 用户态要传的内容；位级 CRC/ACK/仲裁由 CAN 控制器硬件完成，
    本仓不做也不假装。数据字节**语义**为本仓自定义（量产前须登记 DBC）。
  * MAVLink：帧封装遵循 MAVLink v2 规范（STX 0xFD / LEN / INCOMPAT·COMPAT 标志 /
    SEQ / SYSID / COMPID / 3 字节 MSGID / CRC-16-X.25 + CRC_EXTRA），
    但消息号 8100 属**自研消息，未在官方消息集注册**（量产前须走注册流程）；
    payload 语义为本仓自定义。
  * 全部零依赖：struct + 常量，无第三方库。
"""
from __future__ import annotations

import struct

CAN_MAX_DATA = 64          # CAN-FD；经典 CAN 为 8，发送方按上游限制收窄
CAN_ID_MAX = (1 << 29) - 1

MAV_STX = 0xFD
MAV_CRC_EXTRA_8100 = 9     # 自研消息号 8100 的 CRC_EXTRA（修改 payload 布局必须同步改它）


def encode_can(command_id, data):
    """command payload -> CAN-FD 帧描述符。

    command_id: 29-bit 扩展 ID；data: bytes(<=64)。
    """
    cid = int(command_id)
    if not (0 <= cid <= CAN_ID_MAX):
        raise ValueError("CAN1 ID 超 29-bit 范围: %d" % cid)
    data = bytes(data)
    if len(data) > CAN_MAX_DATA:
        raise ValueError("CAN1 数据超长: %d > %d" % (len(data), CAN_MAX_DATA))
    if not data:
        raise ValueError("CAN1 空数据帧拒绝（指令必须带字段）")
    return {"can_id": cid, "dlc": len(data), "data_hex": data.hex()}


def decode_can(descriptor):
    cid = int(descriptor["can_id"])
    if not (0 <= cid <= CAN_ID_MAX):
        raise ValueError("CAN1 ID 超 29-bit 范围")
    data = bytes.fromhex(descriptor["data_hex"])
    if descriptor["dlc"] != len(data):
        raise ValueError("CAN2 DLC 与数据长度不符: %d != %d"
                         % (descriptor["dlc"], len(data)))
    if len(data) > CAN_MAX_DATA:
        raise ValueError("CAN1 数据超长")
    return cid, data


# ---------------------------------------------------------------- MAVLink v2
def crc16_x25(data, crc_extra=0):
    """MAVLink v2 校验：CRC-16-CCITT(X.25)，init 0xFFFF，尾随 CRC_EXTRA。"""
    crc = 0xFFFF
    for b in data + bytes([crc_extra]):
        crc ^= b << 8
        for _ in range(8):
            if crc & 0x8000:
                crc = ((crc << 1) ^ 0x1021) & 0xFFFF
            else:
                crc = (crc << 1) & 0xFFFF
    return crc


def encode_mavlink(msgid, payload, seq=0, sysid=1, compid=1, crc_extra=MAV_CRC_EXTRA_8100):
    """payload bytes -> MAVLink v2 帧（bytes）。

    自研消息号 8100（未注册，量产前须走注册流程）；payload ≤ 255 字节。
    """
    payload = bytes(payload)
    mid = int(msgid)
    if not (0 < mid < 16777216):
        raise ValueError("MAV1 msgid 超范围")
    if not (1 <= len(payload) <= 255):
        raise ValueError("MAV1 payload 长度须在 1..255")
    body = bytes([
        len(payload),
        0, 0,                    # INCOMPAT/COMPAT flags（无签名机制，v0.1 不假装）
        seq & 0xFF, sysid & 0xFF, compid & 0xFF,
        mid & 0xFF, (mid >> 8) & 0xFF, (mid >> 16) & 0xFF,
    ]) + payload
    crc = crc16_x25(body, crc_extra)
    frame = bytes([MAV_STX]) + body + struct.pack("<H", crc)
    return frame


def decode_mavlink(frame, crc_extra=MAV_CRC_EXTRA_8100):
    """MAVLink v2 帧 -> (msgid, payload)。校验失败（含篡改）一律抛错。

    布局：STX(0) LEN(1) INC(2) CMP(3) SEQ(4) SYS(5) COMP(6) MSGID(7..9)
          PAYLOAD(10..10+ln) CHECKSUM(末 2)。
    """
    frame = bytes(frame)
    if len(frame) < 12 or frame[0] != MAV_STX:
        raise ValueError("MAV2 非法帧头")
    ln = frame[1]
    if len(frame) != 12 + ln:
        raise ValueError("MAV2 帧长与 LEN 不符: %d != %d" % (len(frame), 12 + ln))
    body = frame[1:10 + ln]                       # LEN..MSGID+payload（CRC 覆盖域）
    stored = struct.unpack("<H", frame[-2:])[0]
    if crc16_x25(body, crc_extra) != stored:
        raise ValueError("MAV2 校验和不符（可能被篡改）")
    mid = frame[7] | (frame[8] << 8) | (frame[9] << 16)
    payload = frame[10:10 + ln]
    return mid, payload


def pack_attitude(pitch_deg, climb_rate_mps):
    """旋翼快车道 payload -> MAVLink payload bytes（本仓自定义语义）。

    [0:4]  pitch_deg  float32
    [4:8]  climb_rate_mps float32
    [8:12] thrust_reserve float32（保留）
    """
    return struct.pack("<fff",
                       max(-90.0, min(90.0, float(pitch_deg))),
                       max(-20.0, min(20.0, float(climb_rate_mps))),
                       0.0)


def unpack_attitude(payload):
    pitch, climb, _ = struct.unpack("<fff", bytes(payload)[:12])
    return {"pitch_deg": round(pitch, 4), "climb_rate_mps": round(climb, 4)}
