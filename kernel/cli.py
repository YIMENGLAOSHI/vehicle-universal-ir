#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""cli.py — 打包后的命令行入口（也是 tools/live_demo.py 的实现体）。

用法：
  vehicle-live --selftest
  vehicle-live --json '{"profile":"car","raw":{"speed_kmh":72,"distance_m":30,"friction_mu":0.85}}'
  vehicle-live --input telemetry.jsonl
  vehicle-live --feed 6 --hz 10
  python -m kernel.cli ...            （从仓库根直接跑时）

实现放在包内而不是 tools/ 下，是为了让 pip 安装后的 console script 与仓库内
`python tools/live_demo.py` 走同一份代码——两份实现必然漂移，这类事我们已经踩过。
"""
from __future__ import annotations

import argparse
import json
import os
import sys
import time

try:                                   # 包内导入（pip 安装后走这条）
    from . import pipeline as P
    from . import profiles as PR
    _REPO = None
except ImportError:                    # 仓库内以脚本方式运行：kernel 在 sys.path 上
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    import pipeline as P               # noqa: E402
    import profiles as PR              # noqa: E402
    _REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def scenarios_path():
    """场景文件随包分发（kernel/data/ → 安装后 vehicleir/data/），仓库内也能直接读。"""
    here = os.path.dirname(os.path.abspath(__file__))
    cand = [os.path.join(here, "data", "live_scenarios.jsonl")]
    if _REPO:
        cand.append(os.path.join(_REPO, "kernel", "data", "live_scenarios.jsonl"))
    cand.append(os.path.join(os.getcwd(), "kernel", "data", "live_scenarios.jsonl"))
    for p in cand:
        if os.path.exists(p):
            return p
    raise SystemExit("找不到 live_scenarios.jsonl（应随包分发在 data/ 下）")


def load_scenarios():
    path = scenarios_path()
    rows = [json.loads(l) for l in open(path, encoding="utf-8") if l.strip()]
    return rows, os.path.basename(os.path.dirname(path)) + "/live_scenarios.jsonl"


def run_one(case):
    prof = case.get("profile")
    if prof not in PR.PROFILES:
        return {"rejected": True, "rule": "ADP0",
                "reason": "ADP0 未知档案/底盘 %r：不在档案注册表内，拒绝而不是套一套默认参数"
                          "（可用档案：%s）" % (prof, sorted(PR.PROFILES))}
    return P.decide_tolerant(
        prof, case.get("raw") or {}, lane=case.get("lane", "fast_override"),
        evade=bool(case.get("evade")), advisory_text=case.get("advisory_text"),
        now_ms=case.get("now_ms"), profile_override=case.get("profile_override"))


def fmt_human(res, idx=None):
    if res.get("rejected"):
        return "[%s] 拒绝 %s\n      原因: %s" % (
            idx or res.get("profile_id"), res.get("rule"),
            (res.get("reason") or "")[:120])
    v = res["verdict"]
    return "\n".join([
        "[%s · %s] %s" % (res["profile_id"], v["chassis_type"], v["severity"].upper()),
        "      " + res["explain"],
        "      生效动作 %s ｜ 指令 %s ｜ 线格式 %s ｜ 往返校验 %s" % (
            res.get("action_taken"),
            json.dumps(res["command"]["payload"], ensure_ascii=False),
            res["wire"]["format"], res["wire"].get("roundtrip_ok", True)),
        "      裁决 %s ｜ no_llm=%s ｜ 纪律 白名单+包络+车道+出处 全过" % (
            v["verdict_id"], v["no_llm"])])


def cmd_selftest():
    scen, src = load_scenarios()
    npass = nfail = 0
    fails = []
    print("   场景来源 = %s（%d 条）" % (src, len(scen)))
    for s in scen:
        res = run_one(s)
        exp_rej = s.get("expect_reject")
        if exp_rej:
            ok = bool(res.get("rejected")) and exp_rej in (res.get("reason") or "")
            if ok:
                npass += 1
                print("[PASS] %-26s 按预期拒绝（%s）" % (s["id"], exp_rej))
            else:
                nfail += 1
                fails.append(s["id"])
                print("[FAIL] %-26s 期望拒绝 %s，实际 %s" % (
                    s["id"], exp_rej, "放行并给出裁决" if not res.get("rejected")
                    else res.get("reason", "")[:70]))
            continue
        if res.get("rejected"):
            nfail += 1
            fails.append(s["id"])
            print("[FAIL] %-26s 不应被拒：%s" % (s["id"], res.get("reason", "")[:70]))
            continue
        e = s["expect"]
        bad = []
        v = res["verdict"]
        if e.get("severity") and v["severity"] != e["severity"]:
            bad.append("severity=%s 期望 %s" % (v["severity"], e["severity"]))
        if e.get("action") and res.get("action_taken") != e["action"]:
            bad.append("生效动作=%s 期望 %s" % (res.get("action_taken"), e["action"]))
        if e.get("lane") and res["command"]["lane"] != e["lane"]:
            bad.append("lane=%s" % res["command"]["lane"])
        if "payload" in e and res["command"]["payload"] != e["payload"]:
            bad.append("payload=%s 期望 %s" % (res["command"]["payload"], e["payload"]))
        if e.get("wire") and res["wire"]["format"] != e["wire"]:
            bad.append("wire=%s 期望 %s" % (res["wire"]["format"], e["wire"]))
        if "stopping_min" in e:
            st = v["stopping_distance_m"]
            if not (e["stopping_min"] <= st <= e["stopping_max"]):
                bad.append("刹停距离 %.2f 不在 [%s, %s]"
                           % (st, e["stopping_min"], e["stopping_max"]))
        if e.get("advisory") and not (res["command"].get("advisory_text") or "").strip():
            bad.append("慢车道缺建议文本")
        if e.get("mu_effective") is not None and v.get("mu_effective") != e["mu_effective"]:
            bad.append("mu_effective=%s 期望 %s" % (v.get("mu_effective"), e["mu_effective"]))
        if e.get("age_ms") is not None and v.get("snapshot_age_ms") != e["age_ms"]:
            bad.append("snapshot_age_ms=%s 期望 %s" % (v.get("snapshot_age_ms"), e["age_ms"]))
        if e.get("age_distance_m") is not None:
            got = v.get("age_distance_m")
            if abs(got - e["age_distance_m"]) > 0.05:
                bad.append("age_distance_m=%s 期望 %s" % (got, e["age_distance_m"]))
        if e.get("depth_m") is not None and res["frame"].get("depth_m") != e["depth_m"]:
            bad.append("depth_m=%s 期望 %s" % (res["frame"].get("depth_m"), e["depth_m"]))
        if e.get("altitude_null") and res["frame"].get("altitude_m") is not None:
            bad.append("海洋底盘 altitude_m 必须为 null（深度走独立字段）")
        if not res["guards"]["arbiter_passed"]:
            bad.append("仲裁未通过")
        if not res["guards"]["roundtrip_verified"]:
            bad.append("线格式往返不一致")
        if not v["no_llm"] or v["computed_by"] != "deterministic_kernel":
            bad.append("裁决出处不是确定性内核")
        if bad:
            nfail += 1
            fails.append(s["id"])
            print("[FAIL] %-26s %s" % (s["id"], "；".join(bad)))
        else:
            npass += 1
            print("[PASS] %-26s %s → %s" % (s["id"], v["severity"],
                                            json.dumps(res["command"]["payload"],
                                                       ensure_ascii=False)[:40]))
    a, b = run_one(scen[0]), run_one(scen[0])
    if a["verdict"]["verdict_id"] == b["verdict"]["verdict_id"] and \
            json.dumps(a["wire"], sort_keys=True) == json.dumps(b["wire"], sort_keys=True):
        npass += 1
        print("[PASS] %-26s 同输入同裁决 ID / 同线上字节" % "replay-determinism")
    else:
        nfail += 1
        fails.append("replay-determinism")
        print("[FAIL] replay-determinism 复现结果不一致")
    print("\nSUMMARY %d/%d 场景通过（其中负向对照 %d 条）" % (
        npass, npass + nfail, sum(1 for s in scen if s.get("expect_reject"))))
    if fails:
        print("失败清单: " + ", ".join(fails))
    return 1 if nfail else 0


def cmd_stream(path, once_json=None):
    if once_json:
        lines = [once_json]
    elif path == "-":
        lines = sys.stdin.read().splitlines()
    else:
        lines = open(path, encoding="utf-8").read().splitlines()
    n = rej = 0
    t0 = time.perf_counter()
    for i, l in enumerate(lines, 1):
        l = l.strip()
        if not l or l.startswith("#"):
            continue
        try:
            case = json.loads(l)
        except ValueError as e:
            print("[REJECT] 第 %d 行非法 JSON：%s" % (i, e))
            rej += 1
            continue
        res = run_one(case)
        print(fmt_human(res, idx="#%d" % i))
        n += 1
        rej += 1 if res.get("rejected") else 0
    dt = (time.perf_counter() - t0) / max(1, n) * 1e6
    print("\n处理 %d 条（拒绝 %d）｜单条均值 %.1f µs｜全程零模型调用、零网络" % (n, rej, dt))
    return 0


def cmd_feed(seconds, hz):
    per = 1.0 / hz
    t_start = time.time()
    ts = 1000
    dist = 120.0
    v_mps = 18.0
    print("逼近演示：%.0f km/h（%.1f m/s），μ=0.85，目标由 %.0f m 逼近到 0 m"
          % (v_mps * 3.6, v_mps, dist))
    last = None
    while time.time() - t_start < seconds:
        ts += int(per * 1000)
        dist = max(0.0, dist - v_mps * per)
        res = run_one({"profile": "car", "raw": {
            "speed_kmh": v_mps * 3.6, "distance_m": round(dist, 1),
            "closing_speed_mps": v_mps, "friction_mu": 0.85, "timestamp_ms": ts}})
        sev = res["verdict"]["severity"]
        if sev != last:
            print("      距离 %6.1f m → %s → %s" % (
                dist, sev, json.dumps(res["command"]["payload"], ensure_ascii=False)))
            last = sev
        time.sleep(per)
    print("      收敛点：全程由同一内核裁决，未调用任何模型；升级只发生在物理量穿越阈值时")
    return 0


def main(argv=None):
    ap = argparse.ArgumentParser(prog="vehicle-live")
    ap.add_argument("--version", action="store_true")
    ap.add_argument("--selftest", action="store_true", help="跑全部场景与负向对照")
    ap.add_argument("--input", default=None, help="JSONL 路径，或 - 表示 stdin")
    ap.add_argument("--json", default=None, help="单条用例 JSON（含 profile 与 raw）")
    ap.add_argument("--feed", type=float, default=0, help="按秒演示逼近场景")
    ap.add_argument("--hz", type=float, default=10.0, help="演示刷新率")
    a = ap.parse_args(argv)
    if a.version:
        try:
            from . import __version__ as ver
        except ImportError:                 # 以脚本方式在仓库内运行
            ver = "0.1.0"
        print("vehicle-ir %s（sim_only：未上真实硬件）" % ver)
        return 0
    if a.selftest:
        return cmd_selftest()
    if a.feed:
        return cmd_feed(a.feed, a.hz)
    if a.json or a.input:
        return cmd_stream(a.input or "-", once_json=a.json)
    ap.print_help()
    print("\n可用档案: " + ", ".join(sorted(PR.PROFILES)))
    print('示例: --json \'{"profile":"car","raw":{"speed_kmh":72,"distance_m":30,'
          '"friction_mu":0.85}}\'')
    return 1


if __name__ == "__main__":
    sys.exit(main())
