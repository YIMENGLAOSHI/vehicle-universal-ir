import os
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(
    os.path.abspath(__file__))), "kernel"))
from observation_gate import ObservationGate, ObservationRejected  # noqa: E402

BASE = {
    "schema_version": "0.3",
    "message_type": "vehicle_observation",
    "timestamp_ns": 100,
    "clock_domain": "sim_clock",
    "frame_id": "map",
    "sequence": 1,
    "source_id": "lidar",
    "state": {"x_m": 1.0, "y_m": 2.0},
    "uncertainty": {"status": "known", "covariance": [0.04, 0.09]},
    "health": {"status": "ok"},
}


class TestObservationGate(unittest.TestCase):
    """每条拒绝都断言到标签——只断言"抛了异常"是假绿。"""

    def setUp(self):
        self.g = ObservationGate("map", 50, "sim_clock")

    def code(self, obs, now=120):
        with self.assertRaises(ObservationRejected) as cm:
            self.g.accept(obs, now)
        return cm.exception.code

    def test_accept(self):
        out = self.g.accept(BASE, 120)
        self.assertTrue(out["accepted"])
        self.assertEqual(20, out["age_ns"])
        self.assertFalse(out["degraded"])

    def test_missing_state_or_uncertainty_rejected(self):
        """契约必填项缺失 → OBS1（原门禁不查 state/uncertainty）。"""
        for key in ("state", "uncertainty"):
            obs = dict(BASE)
            del obs[key]
            self.assertEqual("OBS1", self.code(obs), key)

    def test_stale_rejected(self):
        self.assertEqual("OBS5", self.code(dict(BASE, timestamp_ns=1)))

    def test_future_rejected(self):
        self.assertEqual("OBS5", self.code(dict(BASE, timestamp_ns=121)))

    def test_frame_rejected(self):
        self.assertEqual("OBS4", self.code(dict(BASE, frame_id="odom")))

    def test_clock_domain_rejected(self):
        self.assertEqual("OBS3", self.code(dict(BASE, clock_domain="gps_wall")))

    def test_version_rejected(self):
        self.assertEqual("OBS2", self.code(dict(BASE, schema_version="0.2")))
        self.assertEqual("OBS2", self.code(dict(BASE, message_type="other")))

    def test_sequence_rollback_rejected(self):
        self.g.accept(BASE, 120)
        self.assertEqual("OBS8", self.code(dict(BASE, sequence=1)))
        # 来源各自单调，不得互相污染
        self.assertTrue(self.g.accept(dict(BASE, source_id="radar", sequence=1),
                                      120)["accepted"])

    def test_health_states(self):
        self.assertEqual("OBS6", self.code(dict(BASE, health={"status": "unknown"})))
        self.assertEqual("OBS6", self.code(dict(BASE, health={"status": "failed"})))
        out = self.g.accept(dict(BASE, health={"status": "degraded"}), 120)
        self.assertTrue(out["degraded"])   # 允许通过，但必须显式告知

    def test_unknown_covariance_not_treated_as_zero(self):
        """文档 §4.2 红线：未知协方差不能默认写成零。"""
        self.assertEqual("OBS7", self.code(dict(BASE, uncertainty={"status": "unknown"})))
        self.assertEqual("OBS7", self.code(dict(
            BASE, uncertainty={"status": "unknown", "covariance": [0.0, 0.0]})))

    def test_known_covariance_must_be_real(self):
        """"known" 必须给出非退化协方差，否则等于谎报完全精确。"""
        self.assertEqual("OBS7", self.code(dict(BASE, uncertainty={"status": "known"})))
        self.assertEqual("OBS7", self.code(dict(
            BASE, uncertainty={"status": "known", "covariance": []})))
        self.assertEqual("OBS7", self.code(dict(
            BASE, uncertainty={"status": "known", "covariance": [0.0, 0.0]})))
        self.assertEqual("OBS7", self.code(dict(
            BASE, uncertainty={"status": "known", "covariance": [-1.0]})))
        self.assertEqual("OBS7", self.code(dict(
            BASE, uncertainty={"status": "bogus", "covariance": [1.0]})))


if __name__ == "__main__":
    unittest.main()
