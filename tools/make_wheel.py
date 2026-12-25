#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""make_wheel.py — 纯标准库构建可安装 wheel（PEP 427）。

为什么自带构建器而不依赖 setuptools：
  * 本机与 CI 都可能没有 setuptools/wheel，且离线环境装不了；
  * wheel 本质就是 zip + dist-info，用标准库完全可以正确产出，
    且构建过程本身可被 CI 校验（装得上、导得进、跑得通）。

布局与 pyproject.toml 一致：kernel/ → 顶层包 vehicleir/，
入口 vehicle-live = vehicleir.cli:main。不打包 tools/ 与 tests/。
"""
from __future__ import annotations

import argparse
import base64
import hashlib
import os
import sys
import zipfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
NAME = "vehicle_ir"


def _version():
    """版本单一来源：kernel/__init__.py 的 __version__。

    原先 4 处各写一遍（含本文件），改版本必漏一处——正是文档 §3.3
    要求"三端版本一致"要防的漂移。取不到就直接失败，绝不回退到某个默认值。
    """
    import re
    txt = open(os.path.join(ROOT, "kernel", "__init__.py"), encoding="utf-8").read()
    m = re.search(r'^__version__ = "([^"]+)"', txt, re.M)
    if not m:
        raise SystemExit("无法从 kernel/__init__.py 取到 __version__")
    return m.group(1)


VERSION = _version()
TAG = "py3-none-any"

FILES_SRC = [                                    # (源目录, 包内前缀)
    (os.path.join(ROOT, "kernel"), "vehicleir"),
]
DATA = [(os.path.join(ROOT, "kernel", "data"), "vehicleir/data")]

METADATA = """Metadata-Version: 2.1
Name: vehicle-ir
Version: {ver}
Summary: 通用载具中间表示与快慢双车道执行框架（确定性裁决内核 + 实时输入演示管道）
Requires-Python: >=3.10
License: MIT
Classifier: Programming Language :: Python :: 3
Description-Content-Type: text/markdown
"""

WHEEL = """Wheel-Version: 1.0
Generator: make_wheel.py (stdlib)
Root-Is-Purelib: true
Tag: {tag}
"""

ENTRY = """[console_scripts]
vehicle-live = vehicleir.cli:main
"""


def _dist_files(ver, tag):
    d = "vehicle_ir-%s.dist-info" % ver
    yield d + "/METADATA", METADATA.format(ver=ver).encode("utf-8")
    yield d + "/WHEEL", WHEEL.format(tag=tag).encode("utf-8")
    yield d + "/entry_points.txt", ENTRY.encode("utf-8")


def collect():
    out = []
    for src_dir, prefix in FILES_SRC:
        for fn in sorted(os.listdir(src_dir)):
            p = os.path.join(src_dir, fn)
            if not os.path.isfile(p) or fn.endswith((".pyc", ".tamper.json")):
                continue
            if fn == "__init__.py" or fn.endswith(".py"):
                out.append(("%s/%s" % (prefix, fn), open(p, "rb").read()))
    for src_dir, prefix in DATA:
        if not os.path.isdir(src_dir):
            continue
        for fn in sorted(os.listdir(src_dir)):
            p = os.path.join(src_dir, fn)
            if os.path.isfile(p):
                out.append(("%s/%s" % (prefix, fn), open(p, "rb").read()))
    return out


def b64sha(data):
    d = hashlib.sha256(data).digest()
    return "sha256=" + base64.urlsafe_b64encode(d).decode("ascii").rstrip("=")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--outdir", default=os.path.join(ROOT, "dist"))
    ap.add_argument("--check", action="store_true", help="只校验既有产物哈希")
    a = ap.parse_args()

    payload = collect() + list(_dist_files(VERSION, TAG))
    record_rows = []
    for arc, data in payload:
        record_rows.append("%s,%s,%d" % (arc, b64sha(data), len(data)))
    record_rows.append("vehicle_ir-%s.dist-info/RECORD,," % VERSION)
    record = ("\n".join(record_rows) + "\n").encode("utf-8")

    wheel = os.path.join(a.outdir, "%s-%s-%s.whl" % (NAME, VERSION, TAG))
    if a.check:
        if not os.path.exists(wheel):
            print("   未找到 wheel：%s" % wheel)
            return 1
        with zipfile.ZipFile(wheel) as z:
            names = set(z.namelist())
            missing = [arc for arc, _ in payload if arc not in names]
            bad = []
            for arc, data in payload:
                if z.read(arc) != data:
                    bad.append(arc)
            rec = z.read("vehicle_ir-%s.dist-info/RECORD" % VERSION)
        print("   文件缺失 = %d ｜ 内容不一致 = %d (%s) ｜ RECORD 一致 = %s" % (
            len(missing), len(bad), bad[:3], rec == record))
        return 0 if (not missing and not bad and rec == record) else 1

    os.makedirs(a.outdir, exist_ok=True)
    # mode="w" 直接覆盖同名产物，不需要先删文件
    with zipfile.ZipFile(wheel, "w", zipfile.ZIP_DEFLATED) as z:
        for arc, data in payload:
            z.writestr(arc, data)
        z.writestr("vehicle_ir-%s.dist-info/RECORD" % VERSION, record)
    print("   写出 %s（%d 个文件，%d 字节）" % (
        os.path.relpath(wheel, ROOT), len(payload) + 1,
        os.path.getsize(wheel)))
    print("   安装：pip install --no-index --no-deps %s" % os.path.relpath(wheel, ROOT))
    print("   验证：python -m vehicleir.cli --selftest")
    return 0


if __name__ == "__main__":
    sys.exit(main())
