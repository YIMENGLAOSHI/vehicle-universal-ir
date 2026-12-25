import os,sys,unittest
sys.path.insert(0,os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))),"kernel"))
from observation_gate import ObservationGate, ObservationRejected
BASE={"schema_version":"0.3","message_type":"vehicle_observation","timestamp_ns":100,
      "clock_domain":"sim_clock","frame_id":"map","sequence":1,"source_id":"lidar",
      "health":{"status":"ok"}}
class TestObservationGate(unittest.TestCase):
 def setUp(self): self.g=ObservationGate("map",50,"sim_clock")
 def test_accept(self): self.assertTrue(self.g.accept(BASE,120)["accepted"])
 def test_stale_rejected(self):
  with self.assertRaises(ObservationRejected): self.g.accept(dict(BASE,timestamp_ns=1),120)
 def test_future_rejected(self):
  with self.assertRaises(ObservationRejected): self.g.accept(dict(BASE,timestamp_ns=121),120)
 def test_frame_rejected(self):
  with self.assertRaises(ObservationRejected): self.g.accept(dict(BASE,frame_id="odom"),120)
 def test_sequence_rollback_rejected(self):
  self.g.accept(BASE,120)
  with self.assertRaises(ObservationRejected): self.g.accept(dict(BASE,sequence=1),120)
 def test_health_unknown_rejected(self):
  with self.assertRaises(ObservationRejected): self.g.accept(dict(BASE,health={"status":"unknown"}),120)
if __name__=="__main__": unittest.main()
