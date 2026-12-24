#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""tests/test_seam.py — 接缝审计迁移（含认领机制的负向对照）。"""
import os
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "kernel"))

from seam import audit_frame_stream, audit_mode_switch  # noqa: E402


def clean_stream():
    frames = [{"unit": i, "value": 20.0 + i * 0.1} for i in range(12)]
    frames += [{"unit": i, "value": 20.0 + i * 0.1} for i in range(20, 34)]
    return frames


class TestFrameStream(unittest.TestCase):

    def test_clean_stream_no_seam(self):
        r = audit_frame_stream(clean_stream())
        self.assertFalse(r["seam"])

    def test_dropout_then_unclaimed_jump_is_seam(self):
        """立项场景：8 帧丢包 + 恢复处瞬间跳变且无认领 => 必须判接缝。
        注意 unit 20 与 clean_stream 的第二段起点重复，必须先去重，
        否则同一 unit 两帧相邻（gap=-1）不构成进入点，跳变根本不进审计。"""
        frames = clean_stream()
        frames = [f for f in frames if f["unit"] != 20]
        frames.append({"unit": 20, "value": 45.0})
        r = audit_frame_stream(frames)
        self.assertTrue(r["seam"])
        self.assertGreater(r["restarts"], 0)

    def test_claimed_jump_is_not_seam(self):
        """负向对照：同一跳变但带显式认领（如 MRM 声明）=> 不判接缝。
        （同样需要先去重 unit 20，见上。）"""
        frames = clean_stream()
        frames = [f for f in frames if f["unit"] != 20]
        frames.append({"unit": 20, "value": 45.0, "claim": True})
        r = audit_frame_stream(frames)
        self.assertFalse(r["seam"])

    def test_params_match_upstream(self):
        from seam import CLAIM_WINDOW, GAP_MIN, JUMP_MAX, MAX_RESTART
        self.assertEqual((GAP_MIN, JUMP_MAX, MAX_RESTART, CLAIM_WINDOW),
                         (4, 0.60, 0.45, 2))


class TestModeSwitch(unittest.TestCase):

    def test_declared_transitions_no_seam(self):
        ts = [{"unit": 1, "priority_delta": 1, "declared": True},
              {"unit": 2, "priority_delta": 1, "declared": True},
              {"unit": 3, "priority_delta": 2, "declared": True}]
        r = audit_mode_switch(ts)
        self.assertFalse(r["seam"])

    def test_undeclared_jump_to_estop_is_seam(self):
        """无声明的突变必须被抓出。注意：上游 claim_window 语义是『距断点
        claim_window 内的任一认领都有效』，所以相邻的前一次已声明迁移会认领
        后一次接缝——测试构造必须让前后两次都无声明。"""
        ts = [{"unit": 1, "priority_delta": 1, "declared": False},
              {"unit": 2, "priority_delta": 3, "declared": False}]
        r = audit_mode_switch(ts)
        self.assertTrue(r["seam"])


if __name__ == "__main__":
    unittest.main()
