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
        """合力必须落在摩擦圆内，且被钳掉的纵向需求必须留痕。

        原测试只断言圆约束；当时实现只钳横向、纵向透传，
        demanded |Fx|=12000 N 超过 μ·Fz≈9506 N 却无任何标记——
        断言失败之外，还暴露了"不可实现的力被静默接受"的建模漏洞。
        """
        o = single_track_derivatives(P, S, dict(C, steering_rad=0.35, fx_front_n=-12000))
        f = o["tire_force_front_n"]
        cap = P["friction_mu"] * o["normal_load_front_n"]
        self.assertLessEqual(math.hypot(f["longitudinal"], f["lateral"]), cap + 1e-6)
        self.assertTrue(o["fx_saturated_front"],
                        "demanded=%s cap=%.1f applied=%s" % (
                            o["fx_front_demanded_n"], cap, f["longitudinal"]))
        self.assertAlmostEqual(f["longitudinal"], -cap, places=6)
        self.assertLessEqual(o["friction_utilization_front"], 1.0 + 1e-9)

    def test_achievable_demand_not_clamped(self):
        """需求在能力内时不得被改动——防止钳制逻辑顺手削掉正常指令。"""
        o = single_track_derivatives(P, S, dict(C, steering_rad=0.0, fx_front_n=-2000))
        self.assertFalse(o["fx_saturated_front"])
        self.assertAlmostEqual(o["tire_force_front_n"]["longitudinal"], -2000.0, places=6)
        self.assertGreater(P["friction_mu"] * o["normal_load_front_n"], 2000.0)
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
