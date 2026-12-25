#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Simulation-only planar 3-DOF single-track vehicle model.

Research baseline only: not a production controller or certified safety model.
Body x is forward, body y is left, and positive yaw is counter-clockwise.
"""
from __future__ import annotations
import math

class VehicleDynamicsError(ValueError):
    """Invalid model parameter, state, or control input."""

def _finite(name, value):
    try:
        x = float(value)
    except (TypeError, ValueError):
        raise VehicleDynamicsError("%s must be numeric" % name)
    if not math.isfinite(x):
        raise VehicleDynamicsError("%s must be finite" % name)
    return x

def _clamp(value, lower, upper):
    return max(lower, min(upper, value))

def _positive(params, name):
    value = _finite(name, params[name])
    if value <= 0:
        raise VehicleDynamicsError("%s must be > 0" % name)
    return value

def single_track_derivatives(params, state, control):
    """Return body-state derivatives, axle loads, tire forces and diagnostics.

    Required params: mass_kg, yaw_inertia_kgm2, lf_m, lr_m, cg_height_m,
    cornering_stiffness_front_n_per_rad, cornering_stiffness_rear_n_per_rad,
    friction_mu. Optional: air_density_kgm3, drag_coefficient,
    frontal_area_m2, rolling_resistance_coefficient.
    Required state: vx_mps, vy_mps, yaw_rate_radps.
    Required control: steering_rad, fx_front_n, fx_rear_n.
    """
    keys = ("mass_kg", "yaw_inertia_kgm2", "lf_m", "lr_m", "cg_height_m",
            "cornering_stiffness_front_n_per_rad",
            "cornering_stiffness_rear_n_per_rad", "friction_mu")
    p = {key: _positive(params, key) for key in keys}
    m, iz, lf, lr = p["mass_kg"], p["yaw_inertia_kgm2"], p["lf_m"], p["lr_m"]
    mu = p["friction_mu"]
    if mu > 2.0:
        raise VehicleDynamicsError("friction_mu must be <= 2.0")
    wheelbase = lf + lr
    vx = _finite("vx_mps", state["vx_mps"])
    vy = _finite("vy_mps", state["vy_mps"])
    yaw_rate = _finite("yaw_rate_radps", state["yaw_rate_radps"])
    steer = _finite("steering_rad", control["steering_rad"])
    fx_front = _finite("fx_front_n", control["fx_front_n"])
    fx_rear = _finite("fx_rear_n", control["fx_rear_n"])

    g = 9.81
    rho = _finite("air_density_kgm3", params.get("air_density_kgm3", 1.225))
    cd = _finite("drag_coefficient", params.get("drag_coefficient", 0.30))
    area = _finite("frontal_area_m2", params.get("frontal_area_m2", 2.2))
    crr = _finite("rolling_resistance_coefficient",
                  params.get("rolling_resistance_coefficient", 0.012))
    if min(rho, cd, area, crr) < 0:
        raise VehicleDynamicsError("drag parameters must be >= 0")

    # Quasi-static longitudinal load transfer from an explicit force estimate.
    ax_guess = (fx_front * math.cos(steer) + fx_rear) / m
    fz_front = m * g * lr / wheelbase - m * ax_guess * p["cg_height_m"] / wheelbase
    fz_rear = m * g * lf / wheelbase + m * ax_guess * p["cg_height_m"] / wheelbase
    fz_front, fz_rear = max(0.0, fz_front), max(0.0, fz_rear)
    normal_total = fz_front + fz_rear
    if normal_total <= 1e-9:
        raise VehicleDynamicsError("normal load collapsed to zero")
    scale = m * g / normal_total
    fz_front, fz_rear = fz_front * scale, fz_rear * scale

    vx_eff = max(abs(vx), 0.5)
    alpha_front = math.atan2(vy + lf * yaw_rate, vx_eff) - steer
    alpha_rear = math.atan2(vy - lr * yaw_rate, vx_eff)
    fy_front_linear = -p["cornering_stiffness_front_n_per_rad"] * alpha_front
    fy_rear_linear = -p["cornering_stiffness_rear_n_per_rad"] * alpha_rear

    # Combined-slip friction circle.
    #
    # 评审修正：原实现只钳横向（cap = sqrt((mu*Fz)^2 - Fx^2)），纵向需求原样透传。
    # 于是 demanded |Fx| > mu*Fz（物理上会抱死/打滑）时，合力可以越过摩擦圆，
    # friction_utilization 能 >1 —— 安全约束层的研究模型不应静默接受不可实现的力。
    # 改为两步：先把纵向需求钳到 μ·Fz（等效轮胎饱和），横向再用剩余附着力，
    # 于是 |F| ≤ μ·Fz 恒成立，且饱和被显式标记。
    fx_front_cap = mu * fz_front
    fx_rear_cap = mu * fz_rear
    fx_front_demanded, fx_rear_demanded = fx_front, fx_rear
    fx_front = _clamp(fx_front, -fx_front_cap, fx_front_cap)
    fx_rear = _clamp(fx_rear, -fx_rear_cap, fx_rear_cap)

    cap_front = math.sqrt(max(0.0, fx_front_cap ** 2 - fx_front ** 2))
    cap_rear = math.sqrt(max(0.0, fx_rear_cap ** 2 - fx_rear ** 2))
    fy_front = _clamp(fy_front_linear, -cap_front, cap_front)
    fy_rear = _clamp(fy_rear_linear, -cap_rear, cap_rear)

    drag = 0.5 * rho * cd * area * vx * abs(vx)
    rolling = crr * m * g * (1.0 if vx > 0 else -1.0 if vx < 0 else 0.0)
    fx_body = fx_front * math.cos(steer) - fy_front * math.sin(steer) + fx_rear
    fy_body = fx_front * math.sin(steer) + fy_front * math.cos(steer) + fy_rear
    ax, ay = (fx_body - drag - rolling) / m, fy_body / m
    yaw_moment = lf * (fx_front * math.sin(steer) + fy_front * math.cos(steer)) - lr * fy_rear

    return {
        "dvx_dt_mps2": ax + yaw_rate * vy,
        "dvy_dt_mps2": ay - yaw_rate * vx,
        "dyaw_rate_dt_radps2": yaw_moment / iz,
        "ax_body_mps2": ax, "ay_body_mps2": ay, "yaw_moment_nm": yaw_moment,
        "normal_load_front_n": fz_front, "normal_load_rear_n": fz_rear,
        "tire_force_front_n": {"longitudinal": fx_front, "lateral": fy_front},
        "tire_force_rear_n": {"longitudinal": fx_rear, "lateral": fy_rear},
        "tire_saturated_front": abs(fy_front - fy_front_linear) > 1e-8,
        "tire_saturated_rear": abs(fy_rear - fy_rear_linear) > 1e-8,
        # 纵向需求被摩擦圆钳掉的显式证据：不可实现的需求不得静默通过
        "fx_saturated_front": abs(fx_front - fx_front_demanded) > 1e-8,
        "fx_saturated_rear": abs(fx_rear - fx_rear_demanded) > 1e-8,
        "fx_front_demanded_n": fx_front_demanded,
        "fx_rear_demanded_n": fx_rear_demanded,
        "friction_utilization_front": math.hypot(fx_front, fy_front) / max(mu * fz_front, 1e-9),
        "friction_utilization_rear": math.hypot(fx_rear, fy_rear) / max(mu * fz_rear, 1e-9),
        "model_scope": "SIMULATION_ONLY_SINGLE_TRACK_3DOF",
    }
