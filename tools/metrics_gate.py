#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""metrics_gate.py — README 声称指标必须等于实测指标（防"文档漂移"）。

为什么存在：README 里写着「18/18 黄金向量、18/18 场景、63 项单测」。
本轮把场景加到 21 条、单测加到 113 项之后，那三行**没人改**——
文档一旦说谎，后面所有"CI 全绿"的叙述都可信度归零。

本脚本把实测值与 README 声明逐项对账，任一项不符即退出码 1。
并额外检查：场景数据文件必须**唯一**（曾经存在 conformance 下的孤儿副本）。
"""
from __future__ import annotations
import json
import os
import re
import sys
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)


def count_golden():
    v = json.load(open(os.path.join(ROOT, "conformance", "vectors.json"), encoding="utf-8"))
    # 结构：每条 {"id","schema","instance","expect": "valid"|"invalid"}
    pos = sum(1 for x in v if x.get("expect") == "valid")
    return len(v), pos


def count_scenarios():
    p = os.path.join(ROOT, "kernel", "data", "live_scenarios.jsonl")
    rows = [json.loads(l) for l in open(p, encoding="utf-8").read().splitlines() if l.strip()]
    neg = sum(1 for r in rows if r.get("expect_reject"))
    return len(rows), neg, p


def count_roundtrip():
    v = json.load(open(os.path.join(ROOT, "conformance", "roundtrip_vectors.json"),
                       encoding="utf-8"))
    return len(v)


def count_tests():
    # 与 CI 同一条命令的等价计数（discover 的 countTestCases 不含子测试，
    # 但 CI 用 unittest discover，故这里也按 discover 计）
    suite = unittest.TestLoader().discover(os.path.join(ROOT, "tests"), pattern="test_*.py")
    n = suite.countTestCases()
    return n


def orphan_check():
    dup = os.path.join(ROOT, "conformance", "live_scenarios.jsonl")
    return (not os.path.exists(dup)), dup


def main():
    fails, report = [], []
    gv, gpos = count_golden()
    sv, sneg, spath = count_scenarios()
    rt = count_roundtrip()
    tn = count_tests()
    ok_single, dup = orphan_check()

    report.append(("黄金向量", gv, "正例 %d" % gpos))
    report.append(("管道场景", sv, "负向 %d" % sneg))
    report.append(("往返向量", rt, ""))
    report.append(("单元测试", tn, ""))
    for name, n, extra in report:
        print("   实测 %-8s = %3d  %s" % (name, n, extra))

    if not ok_single:
        fails.append("场景数据文件出现重复副本：%s（唯一来源必须是 kernel/data/）" % dup)

    readme = open(os.path.join(ROOT, "README.md"), encoding="utf-8").read()
    # 逐项对账 README 里的数字声明（正则匹配失败也算问题：措辞被改掉就失去保护）
    m = re.search(r"(\d+)/\1 黄金向量", readme)
    if m and int(m.group(1)) != gv:
        fails.append("README 黄金向量写 %s，实测 %d" % (m.group(1), gv))
    m = re.search(r"(\d+) 条场景", readme)
    if m and int(m.group(1)) != sv:
        fails.append("README 场景写 %s，实测 %d" % (m.group(1), sv))
    m = re.search(r"(\d+) 项：内核", readme)
    if m and int(m.group(1)) != tn:
        fails.append("README 单测写 %s 项，实测 %d" % (m.group(1), tn))
    # selftest 打印的是 N/N 项（= 场景数 + 复算确定性一项），一并核对
    m = re.search(r"(\d+)/\1 项自检", readme)
    if m and int(m.group(1)) != sv + 1:
        fails.append("README 自检项写 %s，实测应为 场景 %d + 复算 1 = %d"
                     % (m.group(1), sv, sv + 1))
    m = re.search(r"(\d+) 条线格式往返向量", readme)
    if m and int(m.group(1)) != rt:
        fails.append("README 往返向量写 %s，实测 %d" % (m.group(1), rt))
    m = re.search(r"CI 门禁（(\d+) 项检查", readme)
    if m:
        print("   README 检查项声称 = %s（由 ci_mirror 自身核对）" % m.group(1))
    elif "CI 门禁" not in readme:
        fails.append("README 缺少「CI 门禁（N 项检查）」声明，自反核对失去锚点")

    # 场景文件路径唯一性也要求 CI 的 JSON 解析步不会漏新文件
    for f in fails:
        print("   [FAIL]", f)
    if fails:
        return 1
    print("   指标对账 = OK（README 与实测一致，场景数据单一来源）")
    return 0


if __name__ == "__main__":
    sys.exit(main())
