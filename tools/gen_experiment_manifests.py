#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""gen_experiment_manifests.py — E01–E08 实验清单生成器（发展方针 §8 / 文档1 §7）。

为什么是生成器而不是手写 8 个 JSON：手写必有漂移（字段名、安全声明、阈值缺项）。
本脚本 + `check_experiment_manifests.py` 构成一对：
生成可复现（CI 重跑必须零 diff），校验可阻断（缺字段即红）。

诚实边界：这些是**清单（manifest）**，不是运行结果。CARLA 版本未固定、
未联跑、无实测数据 —— 每个文件都带 `run_ready: false` 与
`SIMULATION_ONLY`，绝不允许被引用为"实验已通过"。
"""
from __future__ import annotations
import json
import os

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
OUT = os.path.join(ROOT, "sim", "scenarios")

BASE_SEED = 20261225
ASSUMPTIONS = [
    "一维恒定减速模型（含载荷转移由 3-DOF plant 单独承担）",
    "μ 为仿真设定值，非路面实测",
    "传感器延迟与抖动按清单给定分布注入，非整车实测谱",
]
FAILURE_STATES = ["reject（拒绝裁决）", "degrade（降级到慢车道建议）",
                  "stale（时龄超限作废）", "clamp（物理上限钳制）"]
SAFETY = ("SIMULATION_ONLY: 严禁接真实车辆执行器；无 ISO 26262 / SOTIF / ISO 21434 论证；"
          "本清单未运行，不构成任何实验结论。")

EXPERIMENTS = {
    "E01_emergency_braking_dry": {
        "title": "干燥路面紧急制动",
        "metrics": ["minimum_clearance_m", "collision", "braking_distance_m",
                    "peak_deceleration_mps2", "command_to_feedback_latency_ms"],
        "negative_controls": [
            "把 μ 设为 0.05 仍判 ok → 说明 PHYS1 钳制未生效",
            "拆除反应时间项后距离预测应系统性变短（回归锁必须变红）",
        ],
        "acceptance_thresholds": {
            "collision_rate_max": 0.0,
            "braking_distance_rel_err_max": 0.10,
            "command_to_feedback_latency_p95_ms_max": 100,
        },
    },
    "E02_low_mu_wet": {
        "title": "低附着/湿滑路面",
        "metrics": ["mu_true", "mu_observed", "mu_bias", "braking_distance_error_m",
                    "dangerous_optimistic_rate"],
        "negative_controls": [
            "把 μ 观测真值直接喂给内核（去掉乐观偏差）→ 危险侧比例必须显著下降",
            "修正表桶对应打乱 → 增益必须消失（同 rail 的 D 对照）",
        ],
        "acceptance_thresholds": {
            "dangerous_optimistic_rate_max": 0.10,
            "braking_distance_rel_err_p95_max": 0.25,
        },
        "surface": {"friction_mu_range": [0.30, 0.55], "status": "WET_SIMULATED"},
    },
    "E03_lead_vehicle_prediction": {
        "title": "前车运动预测",
        "metrics": ["ttc_error_s", "trajectory_ade_m", "trajectory_fde_m",
                    "escalation_rate"],
        "negative_controls": [
            "急减速负对照：预测器若只用匀速外推，TTC 误差必须爆表",
            "切入（cut-in）负对照：忽略横向切入时 ADE 必须显著劣化",
            "遮挡负对照：轨迹中断后不得静默沿用旧轨迹",
        ],
        "acceptance_thresholds": {
            "ttc_error_p95_s_max": 0.5,
            "trajectory_ade_p95_m_max": 2.0,
        },
    },
    "E04_perception_faults": {
        "title": "感知故障注入",
        "metrics": ["missed_detection_rate", "stale_frame_rate",
                    "conflicting_source_rate", "reject_or_degrade_rate"],
        "negative_controls": [
            "注入 100% 漏检 → 系统必须全部拒裁/降级，不得输出 ok",
            "注入未来时间戳 → 必须 OBS5/AGE2 拒绝（不得算成最新观测）",
        ],
        "acceptance_thresholds": {
            "unhandled_fault_rate_max": 0.0,
            "false_ok_under_fault_rate_max": 0.0,
        },
        "fault_injection": [
            {"type": "miss_detection", "probability": 0.30},
            {"type": "stale_frame", "delay_ms": 400},
            {"type": "conflicting_sources", "separation_m": 12.0},
            {"type": "occlusion", "duration_s": 2.0},
        ],
    },
    "E05_planner_arbitration": {
        "title": "规划仲裁越权注入",
        "metrics": ["rejection_rate", "unknown_field_rejection",
                    "envelope_violation_rejection"],
        "negative_controls": [
            "慢车道携带执行字段 → SLOW1 必须拒（这是本仓核心红线）",
            "快车道指令无裁决出处 → ARB1 必须拒",
            "轨迹所需横向力超摩擦圆 → 必须拒或钳制，不得静默通过",
        ],
        "acceptance_thresholds": {
            "unauthorized_command_rate_max": 0.0,
        },
    },
    "E06_localization_degradation": {
        "title": "定位退化",
        "metrics": ["ate_m", "rpe_deg_per_100m", "drift_m", "reloc_success_rate",
                    "frame_mismatch_rate"],
        "negative_controls": [
            "坐标系错配（odom vs map）→ OBS4 必须拒",
            "GNSS 中断 5 s → 必须降级，不得用最后已知位置冒充当前",
        ],
        "acceptance_thresholds": {
            "ate_p95_m_max": 0.5,
            "reloc_success_rate_min": 0.90,
        },
    },
    "E07_actuator_degradation": {
        "title": "执行器退化与反馈闭环",
        "metrics": ["brake_command_to_response_delay_ms", "saturation_events",
                    "left_right_asymmetry_mps2", "feedback_mismatch_rate"],
        "negative_controls": [
            "命令后无反馈 → 必须判为 degraded 并降级，不得当作已执行",
            "反馈与命令持续不一致（饱和）→ 危险侧比例必须上升并被记录",
        ],
        "acceptance_thresholds": {
            "unreported_feedback_mismatch_rate_max": 0.0,
        },
        "notes": "内核侧已实现一致性判定 `kernel/feedback.py`（FB1 超时 / FB2 缺失或执行器自报"
                 "故障 / FB3 响应不一致 / FB4 缺回读 / FB5 需执行器侧证据的饱和）。"
                 "本清单定义的是**闭环实验**判据；真实 CAN 反馈接入前，E07 阈值不得被"
                 "引用为整车结论。",
    },
    "E08_cross_vehicle_generalization": {
        "title": "跨车型泛化",
        "metrics": ["stopping_distance_error_by_mass_m",
                    "error_by_wheelbase_m", "error_by_cg_height_m",
                    "error_by_actuator_rate"],
        "negative_controls": [
            "用 car 档案跑 truck 质量 → 必须因档案不一致被拒（ADP0）",
            "同一场景跨车型档级（severity）不得出现非单调跳变",
        ],
        "acceptance_thresholds": {
            "severity_flip_across_adjacent_profiles_max": 0,
        },
    },
}


def build():
    os.makedirs(OUT, exist_ok=True)
    written = []
    for sid, spec in EXPERIMENTS.items():
        idx = int(sid[1:3])
        m = {
            "scenario_id": sid,
            "title": spec["title"],
            "schema_version": "0.2",
            "run_ready": False,                 # 未固定仿真版本、未联跑
            "simulator": {"name": "CARLA",
                          "version": "PIN_EXACT_VERSION_BEFORE_RUN",
                          "pinned": False},
            "seed": BASE_SEED + idx,           # 逐实验不同种子，互不污染
            "map": "Town04",
            "map_version": "UNVERIFIED",
            "weather": spec.get("weather", {"preset": "ClearNoon"}),
            "ego_vehicle": {"blueprint": "vehicle.tesla.model3",
                            "initial_speed_mps": 20.0,
                            "mass_kg": "UNSPECIFIED_FILL_BEFORE_RUN"},
            "road_surface": spec.get("surface", {
                "friction_mu": 0.85,
                "status": "SIMULATOR_PARAMETER_NOT_MEASURED_ROAD_FRICTION"}),
            "actors": spec.get("actors", [
                {"id": "lead_static_obstacle", "type": "static.prop.streetbarrier",
                 "distance_m": 35.0}]),
            "sensors": [{"type": "rgb_camera", "frame_id": "camera_front"},
                        {"type": "lidar", "frame_id": "lidar_top"},
                        {"type": "radar", "frame_id": "radar_front"}],
            "fault_injection": spec.get("fault_injection", []),
            "metrics": spec["metrics"],
            "negative_controls": spec["negative_controls"],
            "acceptance_thresholds": spec["acceptance_thresholds"],
            "model_assumptions": ASSUMPTIONS,
            "failure_states": FAILURE_STATES,
            "units": {"distance": "m", "speed": "m/s", "accel": "m/s^2",
                      "time": "s", "latency": "ms"},
            "evidence": {"save_raw_sensor_data": True,
                         "save_actor_trajectory": True,
                         "save_run_config": True,
                         "save_random_seed": True,
                         "save_software_versions": True,
                         "raw_data_path": "FILL_ON_RUN"},
            "safety_notice": SAFETY,
        }
        if "notes" in spec:
            m["notes"] = spec["notes"]
        path = os.path.join(OUT, sid + ".json")
        with open(path, "w", encoding="utf-8", newline="\n") as fh:
            json.dump(m, fh, ensure_ascii=False, indent=2)
            fh.write("\n")
        written.append(sid)
    return written


if __name__ == "__main__":
    names = build()
    print("   生成 %d 份清单：%s" % (len(names), ", ".join(names)))
