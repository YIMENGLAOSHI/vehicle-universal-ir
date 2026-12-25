#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""check_experiment_manifests.py — E01–E08 清单的结构与诚实性校验（CI 门）。

只干一件事：**挡住"清单看着齐、实则不能复核"**。
校验项：
  1. 八份齐全（E01–E08），JSON 可解析；
  2. 必备字段齐全：seed / metrics / negative_controls / acceptance_thresholds /
     model_assumptions / failure_states / units / evidence / safety_notice；
  3. 阈值必须是**预声明的数值**，不得是 "TBD" 之类占位；
  4. 负向对照不得为空（没有负对照的实验等于自证）；
  5. 安全声明必须含 SIMULATION_ONLY；
  6. 未运行状态必须显式 `run_ready: false`——禁止把清单伪装成结果；
  7. 种子逐实验唯一（避免同一随机流被多个实验复用）。
退出码 1 = 不合格。本脚本不改文件，只判。
"""
from __future__ import annotations
import json
import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
OUT = os.path.join(ROOT, "sim", "scenarios")
EXPECT = ["E01_emergency_braking_dry", "E02_low_mu_wet",
          "E03_lead_vehicle_prediction", "E04_perception_faults",
          "E05_planner_arbitration", "E06_localization_degradation",
          "E07_actuator_degradation", "E08_cross_vehicle_generalization"]
REQUIRED = ("scenario_id", "seed", "metrics", "negative_controls",
            "acceptance_thresholds", "model_assumptions", "failure_states",
            "units", "evidence", "safety_notice", "run_ready", "simulator",
            "map", "road_surface")
PLACEHOLDERS = ("tbd", "todo", "none", "n/a", "?", "")


def numeric(v):
    return isinstance(v, (int, float)) and not isinstance(v, bool)


def main():
    fails, notes = [], []
    seen_seeds = {}
    for sid in EXPECT:
        path = os.path.join(OUT, sid + ".json")
        if not os.path.exists(path):
            fails.append("缺清单 %s.json" % sid)
            continue
        try:
            m = json.load(open(path, encoding="utf-8"))
        except Exception as e:
            fails.append("%s 解析失败 %s" % (sid, type(e).__name__))
            continue

        missing = [k for k in REQUIRED if k not in m]
        if missing:
            fails.append("%s 缺字段: %s" % (sid, missing))
            continue

        if not isinstance(m["negative_controls"], list) or not m["negative_controls"]:
            fails.append("%s 负向对照为空——没有负对照的实验等于自证" % sid)
        if not m["acceptance_thresholds"]:
            fails.append("%s 无预声明阈值" % sid)
        for k, v in m["acceptance_thresholds"].items():
            if not numeric(v):
                fails.append("%s 阈值 %s=%r 非数值（预声明必须可判定）" % (sid, k, v))
            if isinstance(v, str) and v.strip().lower() in PLACEHOLDERS:
                fails.append("%s 阈值 %s 是占位符" % (sid, k))
        if "SIMULATION_ONLY" not in m["safety_notice"]:
            fails.append("%s 缺 SIMULATION_ONLY 声明" % sid)
        if m["run_ready"] is not False:
            fails.append("%s run_ready 必须显式为 false（清单未运行，不得伪装成结果）" % sid)
        if m["simulator"].get("pinned") is not False:
            fails.append("%s simulator.pinned 应为 false（版本未固定）" % sid)
        for key in ("save_random_seed", "save_software_versions"):
            if not m["evidence"].get(key):
                fails.append("%s evidence 缺 %s" % (sid, key))
        seed = m["seed"]
        if not numeric(seed):
            fails.append("%s seed 非数值" % sid)
        elif seed in seen_seeds:
            fails.append("%s 与 %s 共用种子 %s（随机流复用会让结果互相污染）"
                         % (sid, seen_seeds[seed], seed))
        else:
            seen_seeds[seed] = sid

    n_controls = 0
    for sid in EXPECT:
        path = os.path.join(OUT, sid + ".json")
        if os.path.exists(path):
            n_controls += len(json.load(open(path, encoding="utf-8"))
                              .get("negative_controls", []))
    notes.append("%d 份清单、%d 条负向对照、%d 个唯一种子"
                 % (len(EXPECT), n_controls, len(seen_seeds)))

    for f in fails:
        print("   [FAIL]", f)
    if fails:
        return 1
    print("   清单校验 = OK ｜", "; ".join(notes))
    print("   注意：校验通过只代表清单结构齐备，**不代表实验已运行**（run_ready=false）")
    return 0


if __name__ == "__main__":
    sys.exit(main())
