"""V3：Drive Gate 集成观测映射层（plan1 §2.5 V3）。

验收条件：原有只读边界和物理裁决独立性保持。
 - 独立性 = 同一物理帧经两条输入路径（经典适配器 / 严格映射层）必须得到
   相同的物理裁决（severity / stopping / margin），映射层不得改写裁决逻辑；
 - 只读边界 = 映射路径不新增下发行为，wire/守卫与经典路径同源；
 - 诚实性 = 映射拒绝（MAP*）必须显式成为裁决层错误，绝不回退到
   零填充帧或墙上时间戳。
"""

from __future__ import annotations

import json
import sys
import unittest

sys.path.insert(0, "kernel")

import pipeline  # noqa: E402

NOW_MS = 1_700_000_000_100


def _observation(**over):
    obs = {
        "schema_version": "0.3",
        "frame_id": "base_link",
        "timestamp_ns": 1_700_000_000_000_000_000,
        "clock_domain": "sim_monotonic",
        "sequence": 7,
        "state": {"x_m": 10.0, "y_m": 20.0, "vx_mps": 3.0, "vy_mps": 4.0,
                  "yaw_rad": 0.1, "yaw_rate_radps": 0.01},
        "uncertainty": {"status": "ok"},
        "health": {"status": "ok", "diagnostics": []},
    }
    obs.update(over)
    return obs


def _inputs(**over):
    d = {"accel_mps2": 1.5,
         "obstacle": {"present": True, "distance_m": 30.0,
                      "closing_speed_mps": 0.0},
         "friction_mu": 0.9,
         "require_explicit_health": False}
    d.update(over)
    return d


class TestDecideFromObservation(unittest.TestCase):

    def test_end_to_end_mapping_pipeline(self):
        out = pipeline.decide_from_observation(
            "car", _observation(), observation_inputs=_inputs(), now_ms=NOW_MS)
        self.assertEqual(out["verdict"]["computed_by"], "deterministic_kernel")
        self.assertTrue(out["guards"]["no_llm_in_fast_lane"])
        self.assertTrue(out["guards"]["sim_only_profile"])
        om_ = out["observation_mapping"]
        self.assertEqual(om_["mapping_version"], "0.1.0")
        self.assertEqual(len(om_["source_hash"]), 64)
        self.assertIn("accel_mps2", om_["externally_supplied"])
        # 物理量确实来自映射帧：速度 = hypot(3, 4)
        self.assertEqual(out["verdict"]["speed_mps"], 5.0)

    def test_determinism_same_input_same_receipt(self):
        kw = dict(observation_inputs=_inputs(), now_ms=NOW_MS)
        a = pipeline.decide_from_observation("car", _observation(), **kw)
        b = pipeline.decide_from_observation("car", _observation(), **kw)
        self.assertEqual(a["verdict"]["verdict_id"], b["verdict"]["verdict_id"])
        self.assertEqual(a["observation_mapping"]["source_hash"],
                         b["observation_mapping"]["source_hash"])

    def test_map_rejection_is_explicit_not_fabricated(self):
        with self.assertRaises(pipeline.PipelineError) as ctx:
            pipeline.decide_from_observation(
                "car", _observation(),
                observation_inputs=_inputs(accel_mps2=None), now_ms=NOW_MS)
        self.assertEqual(ctx.exception.rule, "MAP")
        self.assertIn("MAP3", str(ctx.exception))

    def test_stale_observation_rejected_with_map6(self):
        stale = _observation(timestamp_ns=1_699_999_999_000_000_000)
        with self.assertRaises(pipeline.PipelineError) as ctx:
            pipeline.decide_from_observation(
                "car", stale, observation_inputs=_inputs(), now_ms=NOW_MS)
        self.assertIn("MAP6", str(ctx.exception))

    def test_physical_adjudication_independent_of_input_path(self):
        """同一物理帧：经典适配器路径 vs 映射路径 → 相同物理裁决。"""
        classic = pipeline.decide(
            "car", {"speed_mps": 5.0, "accel_mps2": 1.5,
                    "distance_m": 30.0, "closing_speed_mps": 0.0,
                    "friction_mu": 0.9, "timestamp_ms": 1700000000000},
            now_ms=NOW_MS)
        mapped = pipeline.decide_from_observation(
            "car", _observation(), observation_inputs=_inputs(), now_ms=NOW_MS)
        for k in ("severity", "stopping_distance_m", "margin_m", "speed_mps"):
            self.assertEqual(classic["verdict"][k], mapped["verdict"][k],
                             "裁决物理量随输入路径漂移：%s" % k)
        # frame_id 方案不同（适配器 urn:gw-<ts> vs 观测自带 base_link），
        # verdict_id 允许不同；物理量必须一致。

    def test_read_only_boundary_unchanged(self):
        out = pipeline.decide_from_observation(
            "car", _observation(), observation_inputs=_inputs(), lane="slow_advice",
            now_ms=NOW_MS)
        self.assertEqual(out["wire"]["format"], "none", "慢车道不得下发线格式")
        self.assertFalse(out["evade_requested"])
        self.assertNotIn("brake_pct", json.dumps(out["command"].get("payload")))


if __name__ == "__main__":
    unittest.main()
