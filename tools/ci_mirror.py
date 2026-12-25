#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""ci_mirror.py — 本地跑与 CI 逐字相同的关卡，一条命令。

为什么存在：本仓已多次踩"本地绿、CI 红"——`copy` 不在白名单、
`io/tarfile` 不在白名单、pytest 不可用、CRLF 差异。根因都是**本地校验与
CI 定义各写一遍，然后漂移**。所以这里直接**从 workflow 文件解析**零依赖白名单，
不复制常量：改了 CI 的 std 集，本镜像自动跟随。

用法：python tools/ci_mirror.py [--quick]
  --quick 跳过较慢的 lean 校验与演示冒烟。
退出码：任一关卡失败即 1（可直接当提交前门）。
"""
from __future__ import annotations

import argparse
import json
import os
import re
import subprocess
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
WF = os.path.join(ROOT, ".github", "workflows", "conformance.yml")


def std_from_workflow():
    """从 conformance.yml 里抠出 std = {...} —— 避免与 CI 各写一份。"""
    txt = open(WF, encoding="utf-8").read()
    m = re.search(r"std\s*=\s*\{([^}]*)\}", txt, re.S)
    if not m:
        raise SystemExit("无法从 workflow 解析 std 集：CI 定义格式变了，先修这里")
    return set(x.strip().strip('"\'') for x in m.group(1).split(",") if x.strip())


def ast_gate():
    import ast
    import pathlib
    std = std_from_workflow()
    roots = [pathlib.Path(ROOT) / r for r in ("kernel", "tools", "tests")]
    local = {p.stem for r in roots for p in r.glob("*.py")}
    allow = std | local
    bad = []
    for root in roots:
        for f in root.glob("*.py"):
            mods = set()
            for n in ast.walk(ast.parse(f.read_text(encoding="utf-8"))):
                if isinstance(n, ast.Import):
                    mods |= {a.name.split(".")[0] for a in n.names}
                elif isinstance(n, ast.ImportFrom) and n.module and n.level == 0:
                    mods.add(n.module.split(".")[0])
            extra = sorted(m for m in mods if m not in allow)
            if extra:
                bad.append("%s: %s" % (f.name, extra))
    return (not bad), ("白名单取自 workflow，共 %d 项" % len(std)) + (
        "" if not bad else " ｜ 越界: " + "; ".join(bad))


def json_gate():
    import glob
    n = 0
    for pat in ("schemas/*.json", "conformance/*.json", "receipts/*.json",
                "kernel/data/*.jsonl"):
        for f in glob.glob(os.path.join(ROOT, pat)):
            if f.endswith(".jsonl"):
                for i, line in enumerate(open(f, encoding="utf-8"), 1):
                    if line.strip():
                        json.loads(line)
                        n += 1
            else:
                json.load(open(f, encoding="utf-8"))
                n += 1
    return True, "%d 个 JSON/JSONL 可解析" % n


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--quick", action="store_true")
    a = ap.parse_args()

    steps = [("零依赖断言（白名单与 CI 同源）", None, ast_gate),
             ("JSON 可解析", None, json_gate),
             ("黄金向量", ["tools/vehicle_check.py", "selftest"], None),
             ("单测", ["-m", "unittest", "discover", "-s", "tests", "-p", "test_*.py"], None),
             ("演示管道自检", ["tools/live_demo.py", "--selftest"], None),
             ("wheel 构建一致性", ["tools/make_wheel.py", "--outdir", "dist"], None),
             ("wheel --check", ["tools/make_wheel.py", "--outdir", "dist", "--check"], None),
             ("sdist 构建一致性", ["tools/make_sdist.py", "--outdir", "dist"], None),
             ("sdist --check", ["tools/make_sdist.py", "--outdir", "dist", "--check"], None),
             ("铁路工件复算", ["training/train_rail_mu.py", "--check"], None)]
    if not a.quick:
        steps += [("Lean 回执校验", ["tools/verify_lean.py"], None),
                  ("立项演示冒烟", ["demo_fastslow.py"], None)]

    fails = []
    for name, cmd, fn in steps:
        if fn:
            ok, note = fn()
        else:
            p = subprocess.run([sys.executable] + cmd, cwd=ROOT,
                               capture_output=True, text=True, encoding="utf-8",
                               errors="replace")
            ok = p.returncode == 0
            tail = (p.stdout or p.stderr or "").strip().splitlines()
            note = tail[-1][:110] if tail else ""
        print("   [%s] %-30s %s" % ("OK  " if ok else "FAIL", name, note))
        if not ok:
            fails.append(name)
    print("\n   %d/%d 关卡通过" % (len(steps) - len(fails), len(steps)))
    if fails:
        print("   失败: " + ", ".join(fails))
    return 1 if fails else 0


if __name__ == "__main__":
    sys.exit(main())
