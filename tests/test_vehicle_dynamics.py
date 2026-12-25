#!/usr/bin/env python3
# -*- coding: utf-8 -*-
import math, os, sys, unittest
sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "kernel"))
from vehicle_dynamics import VehicleDynamicsError, single_track_derivatives

P={"mass_kg":1600.0,"yaw_inertia_kgm2":2500.0,"lf_m":1.2,"lr_m":1.6,
   "cg_height_m":0.55,"cornering_stiffness_front_n_per_rad":80000.0,
   "cornering_stiffness_rear_n_per_rad":85000.0,"friction_mu":0.85}
S={"vx_mps":20.0,"vy_mps":0.0,"yaw_rate_radps":0.0}
C={"steering_rad":0.0,"fx_front_n":0.0,"fx_rear_n":0.0}

class TestSingleTrack(unittest.TestCase):
    def test_straight_coast_finite(self):
        o=single_track_derivatives(P,S,C)
        self.assertTrue(math.isfinite(o["dvx_dt_mps2"]))
        self.assertAlmostEqual(o["dvy_dt_mps2"],0.0,places=8)
        self.assertAlmostEqual(o["dyaw_rate_dt_radps2"],0.0,places=8)
        self.assertAlmostEqual(o["normal_load_front_n"]+o["normal_load_rear_n"],1600*9.81,places=5)
    def test_braking_load_transfer(self):
        coast=single_track_derivatives(P,S,C)
        brake=single_track_derivatives(P,S,dict(C,fx_front_n=-5000,fx_rear_n=-5000))
        self.assertGreater(brake["normal_load_front_n"],coast["normal_load_front_n"])
        self.assertLess(brake["normal_load_rear_n"],coast["normal_load_rear_n"])
    def test_friction_circle(self):
        o=single_track_derivatives(P,S,dict(C,steering_rad=0.35,fx_front_n=-12000))
        f=o["tire_force_front_n"]
        self.assertLessEqual(math.hypot(f["longitudinal"],f["lateral"]),
                             P["friction_mu"]*o["normal_load_front_n"]+1e-6)
    def test_tire_saturation(self):
        o=single_track_derivatives(P,dict(S,vy_mps=8,yaw_rate_radps=0.8),
                                   dict(C,steering_rad=-0.4))
        self.assertTrue(o["tire_saturated_front"] or o["tire_saturated_rear"])
    def test_bad_mu_rejected(self):
        with self.assertRaises(VehicleDynamicsError):
            single_track_derivatives(dict(P,friction_mu=2.5),S,C)
    def test_nan_rejected(self):
        with self.assertRaises(VehicleDynamicsError):
            single_track_derivatives(P,dict(S,vx_mps=float("nan")),C)

if __name__=="__main__": unittest.main()
