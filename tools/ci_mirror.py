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
    # 扫描范围必须与 CI 一致（kernel/tools/tests）——否则镜像与 CI 口径漂移。
    # training/ 只贡献「仓内模块名」豁免（如 tests 引 data_gen），不参与扫描：
    # 训练侧允许 sklearn，部署内核不允许。
    roots = [pathlib.Path(ROOT) / r for r in ("kernel", "tools", "tests")]
    local = {p.stem for r in roots for p in r.glob("*.py")}
    local |= {p.stem for p in (pathlib.Path(ROOT) / "training").glob("*.py")}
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


def eol_gate():
    """行尾取证只用 `git ls-files --eol`（权威）。

    绝不用 `git show | python` 数 CR——PowerShell 管道会把 LF 改写成 CRLF，
    本仓据此误判过一次「blob 有 85 个 CR」。
    """
    p = subprocess.run(["git", "ls-files", "--eol"], cwd=ROOT, capture_output=True,
                       text=True, encoding="utf-8", errors="replace")
    if p.returncode != 0:
        return False, "git ls-files --eol 失败"
    bad = []
    for line in p.stdout.splitlines():
        head, _, path = line.partition("\t")
        cols = head.split()
        if len(cols) >= 2 and cols[0] in ("i/crlf", "i/mixed"):
            bad.append("%s %s" % (cols[0], path))
    return (not bad), ("索引行尾全部规范" if not bad
                       else "非 LF 索引文件: " + "; ".join(bad[:4]))


def workflow_gate():
    """workflow 模板体检（文档 §2.2 第 2 条）。

    查三件本仓真出过事的地方：
      1. `${{ ... }}` 是否被 Python .format 吞掉（残留 `${ {` / 未闭合 / 空表达式）；
      2. 生成 workflow 的脚本里 `.format(` 与 `${{` 是否同现（同类病根复发点）；
      3. release 发布步是否仍显式屏蔽 OIDC 环境变量（twine 会优先用 OIDC 忽略 token）。
    """
    import glob
    wf_dir = os.path.join(ROOT, ".github", "workflows")
    bad = []
    for f in sorted(glob.glob(os.path.join(wf_dir, "*.yml"))):
        txt = open(f, encoding="utf-8").read()
        name = os.path.basename(f)
        if "\t" in txt:
            bad.append("%s: 含 Tab（YAML 禁止）" % name)
        for m in re.finditer(r"\$\{([^}]*)\}?\}?", txt):
            frag = m.group(0)
            if frag == "${{":
                continue
            if re.match(r"\$\{\{\s*\}\}", frag):
                bad.append("%s: 空表达式 ${{}}" % name)
            elif "${{" in frag and "}}" not in frag:
                bad.append("%s: 未闭合的 ${{" % name)
        if re.search(r"\$\{\s", txt):
            bad.append("%s: 出现 '${' 后接空格——疑似被 format 拆坏的表达式" % name)
    # 生成器风险：脚本**在代码里**（不是注释里）同时使用 .format() 与 ${{ 模板，
    # 正是 seam-audit 那次把 Actions 表达式吞掉的病根。用 AST 判定，避免注释误报。
    import ast
    for f in sorted(glob.glob(os.path.join(ROOT, "tools", "*.py"))) + \
            sorted(glob.glob(os.path.join(ROOT, "training", "*.py"))):
        tree = ast.parse(open(f, encoding="utf-8").read())
        has_format_call = any(isinstance(n, ast.Call) and isinstance(n.func, ast.Attribute)
                              and n.func.attr == "format" for n in ast.walk(tree))
        has_expr = any(isinstance(n, ast.Constant) and isinstance(n.value, str)
                       and "${{" in n.value for n in ast.walk(tree))
        if has_format_call and has_expr:
            bad.append("%s: 代码中 .format() 与 ${{ 同现（曾吞掉 Actions 表达式）"
                       % os.path.basename(f))
    rel = os.path.join(wf_dir, "release.yml")
    if os.path.exists(rel):
        txt = open(rel, encoding="utf-8").read()
        if "unset ACTIONS_ID_TOKEN_REQUEST_URL" not in txt:
            bad.append("release.yml: 未屏蔽 OIDC 环境变量——twine 会忽略 token 改走可信发布")
    return (not bad), ("workflow 表达式与发布配置正常" if not bad
                       else "; ".join(bad[:3]))


def schema_gate():
    """契约红线：4 份 Schema 必须 additionalProperties:false；新增字段必须可选。"""
    bad = []
    files = [f for f in os.listdir(os.path.join(ROOT, "schemas")) if f.endswith(".json")]
    for fn in sorted(files):
        d = json.load(open(os.path.join(ROOT, "schemas", fn), encoding="utf-8"))
        if d.get("additionalProperties") is not False:
            bad.append("%s: additionalProperties 未设为 false" % fn)
        req = set(d.get("required", []))
        # 本仓的向后兼容做法是"只加可选字段"，出现必填新键即为破坏性变更
        optional_add = {"depth_m", "snapshot_age_ms", "age_distance_m",
                        "reaction_time_used_s", "a_target_frac"}
        for k in sorted(optional_add & req):
            bad.append("%s: 增量字段 %s 落进了 required（破坏向后兼容）" % (fn, k))
    declared = set()
    for fn in files:
        declared |= set(json.load(open(os.path.join(ROOT, "schemas", fn),
                                       encoding="utf-8")).get("properties", {}))
    missing = {"depth_m", "snapshot_age_ms", "age_distance_m",
               "reaction_time_used_s", "a_target_frac"} - declared
    if missing:
        bad.append("增量字段未在 Schema 中声明: %s" % sorted(missing))
    return (not bad), ("%d 份 Schema 合规" % len(files) if not bad else "; ".join(bad[:3]))


def wheel_entry_gate():
    """装后入口点的本地等价核（CI 也跑同一断言）。

    存在理由：run#39 里 CI 因写死 `vehicle_ir-0.1.0.dist-info` 而 KeyError，
    本地镜像当时没有这一步，于是"本地绿、CI 红"又发生一次。
    """
    import glob
    import zipfile
    import re as _re
    ver = None
    txt = open(os.path.join(ROOT, "kernel", "__init__.py"), encoding="utf-8").read()
    m = _re.search(r'^__version__ = "([^"]+)"', txt, re.M)
    if m:
        ver = m.group(1)
    whls = glob.glob(os.path.join(ROOT, "dist", "vehicle_ir-*.whl"))
    if not whls:
        return False, "dist/ 无 wheel（先跑构建步）"
    target = [w for w in whls if ver and os.path.basename(w) == "vehicle_ir-%s-py3-none-any.whl" % ver]
    if not target:
        return False, "没有与 kernel __version__=%s 对应的 wheel：%s" % (
            ver, [os.path.basename(x) for x in whls])
    z = zipfile.ZipFile(target[0])
    names = [n for n in z.namelist() if n.endswith(".dist-info/entry_points.txt")]
    if len(names) != 1:
        return False, "entry_points.txt 定位异常（%d 个）" % len(names)
    e = z.read(names[0]).decode()
    if "vehicle-live = vehicleir.cli:main" not in e:
        return False, "console script 未声明"
    if not names[0].startswith("vehicle_ir-%s.dist-info/" % ver):
        return False, "dist-info 目录版本与 kernel 不一致：%s" % names[0]
    return True, "wheel %s 入口点与 dist-info 自洽" % ver


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--quick", action="store_true")
    a = ap.parse_args()

    steps = [("零依赖断言（白名单与 CI 同源）", None, ast_gate),
             ("JSON 可解析", None, json_gate),
             ("行尾取证（ls-files --eol）", None, eol_gate),
             ("workflow 模板与发布配置体检", None, workflow_gate),
             ("Schema 契约红线", None, schema_gate),
             ("黄金向量", ["tools/vehicle_check.py", "selftest"], None),
             ("单测", ["-m", "unittest", "discover", "-s", "tests", "-p", "test_*.py"], None),
             ("演示管道自检", ["tools/live_demo.py", "--selftest"], None),
             ("README 指标对账", ["tools/metrics_gate.py"], None),
             ("版本单源一致", ["tools/version_consistency.py"], None),
             ("wheel 构建一致性", ["tools/make_wheel.py", "--outdir", "dist"], None),
             ("wheel --check", ["tools/make_wheel.py", "--outdir", "dist", "--check"], None),
             ("wheel 入口点自洽（版本/dist-info）", None, wheel_entry_gate),
             ("sdist 构建一致性", ["tools/make_sdist.py", "--outdir", "dist"], None),
             ("sdist --check", ["tools/make_sdist.py", "--outdir", "dist", "--check"], None),
             ("铁路工件复算", ["training/train_rail_mu.py", "--check"], None),
             ("地面车回放可复算", ["tools/replay_ground_wheel.py", "--check"], None),
             ("实验清单结构与诚实性", ["tools/check_experiment_manifests.py"], None),
              ("跨仓契约对齐与收据哈希", ["tools/contract_align.py"], None),
              ("回执与执行一致性（EV1）", ["tools/receipt_integrity.py"], None),
              ("凭据与本机路径扫描", ["tools/secret_scan.py"], None)]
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
    # 自反核对：README 里写的「CI 全部 N 道关卡」必须等于本镜像实际关卡数
    rtxt = open(os.path.join(ROOT, "README.md"), encoding="utf-8").read()
    total_steps = len(steps) + (2 if a.quick else 0)   # 全量口径（含 lean 与演示冒烟）
    rtxt = open(os.path.join(ROOT, "README.md"), encoding="utf-8").read()
    m = re.search(r"CI 门禁（(\d+) 项检查", rtxt)
    if not m:
        # 声明句被改写就等于这道门失效——宁可报红，也不静默放行
        print("   [FAIL] README 里找不到「CI 门禁（N 项检查）」声明，自反核对无法进行")
        return 1
    if int(m.group(1)) != total_steps:
        print("   [FAIL] README 声称 %s 项检查，本镜像全量实际 %d 项——README 需同步"
              % (m.group(1), total_steps))
        return 1
    mode = "全量" if not a.quick else "--quick（跳过 %d 道慢门）" % 2
    print("   README 声称检查项 = 全量实测 = %d；本次以 %s 跑了 %d 道"
          % (total_steps, mode, len(steps)))
    return 1 if fails else 0


if __name__ == "__main__":
    sys.exit(main())
