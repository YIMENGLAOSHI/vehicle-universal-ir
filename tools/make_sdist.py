#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""make_sdist.py — 纯标准库构建 sdist（tar.gz，PEP 517 源分布）。

为什么不用 `python -m build`：本机与内网通常没有 build/setuptools（实测确认）。
sdist 本质就是 `<name>-<version>/` 前缀的 tar.gz + PKG-INFO，标准库 tarfile 足够。

包含：kernel/（安装时映射为 vehicleir）、pyproject.toml、README.md、LICENSE、
docs/ 里的两份对外说明。排除：tests/、tools/、dist/、__pycache__、*.tamper.json
（tools/ 依赖仓库目录结构，打进源分布只会让装出来的东西误导人）。
"""
from __future__ import annotations

import argparse
import hashlib
import io
import os
import tarfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
NAME = "vehicle_ir"


def _version():
    """版本单一来源：kernel/__init__.py（与 make_wheel 一致，不再各写一份）。"""
    import re
    txt = open(os.path.join(ROOT, "kernel", "__init__.py"), encoding="utf-8").read()
    m = re.search(r'^__version__ = "([^"]+)"', txt, re.M)
    if not m:
        raise SystemExit("无法从 kernel/__init__.py 取到 __version__")
    return m.group(1)


VERSION = _version()

INCLUDE_DIRS = ["kernel"]
INCLUDE_FILES = ["pyproject.toml", "README.md", "LICENSE",
                 "docs/RELEASE-NOTES.md", "docs/INDUSTRY-SELECTION.md"]
EXCLUDE_NAMES = {"__pycache__"}
EXCLUDE_SUFFIX = (".pyc", ".tamper.json")

PKG_INFO = """Metadata-Version: 2.1
Name: vehicle-ir
Version: {ver}
Summary: 通用载具中间表示与快慢双车道执行框架（确定性裁决内核 + 实时输入演示管道）
Requires-Python: >=3.10
License: MIT
Description-Content-Type: text/markdown
"""


def wanted(rel):
    parts = rel.replace("\\", "/").split("/")
    if any(p in EXCLUDE_NAMES for p in parts):
        return False
    if rel.endswith(EXCLUDE_SUFFIX):
        return False
    return True


def payload(prefix):
    out = []
    for d in INCLUDE_DIRS:
        base = os.path.join(ROOT, d)
        for dirpath, dirnames, filenames in os.walk(base):
            dirnames[:] = [x for x in dirnames if x not in EXCLUDE_NAMES]
            rel_dir = os.path.relpath(dirpath, ROOT).replace("\\", "/")
            for fn in sorted(filenames):
                rel = "%s/%s" % (rel_dir, fn)
                if not wanted(rel):
                    continue
                # 只收源码与随包数据；其余（缓存、临时样本、本地笔记）不进分布
                if not (fn.endswith(".py") or rel.startswith("kernel/data/")):
                    continue
                out.append((rel, "%s/%s" % (prefix, rel)))
    for rel in INCLUDE_FILES:
        p = os.path.join(ROOT, rel.replace("/", os.sep))
        if os.path.exists(p):
            out.append((rel, "%s/%s" % (prefix, rel)))
    return out


def build(outdir):
    prefix = "%s-%s" % (NAME, VERSION)
    os.makedirs(outdir, exist_ok=True)
    path = os.path.join(outdir, "%s.tar.gz" % prefix)
    entries = payload(prefix)
    buf = PKG_INFO.format(ver=VERSION).encode("utf-8")
    with tarfile.open(path, "w:gz", format=tarfile.GNU_FORMAT) as tf:
        ti = tarfile.TarInfo(prefix)
        ti.type = tarfile.DIRTYPE
        ti.mode = 0o755
        ti.mtime = 0
        tf.addfile(ti)
        for rel, arc in entries:
            data = open(os.path.join(ROOT, rel.replace("/", os.sep)), "rb").read()
            ti = tarfile.TarInfo(arc)
            ti.size = len(data)
            ti.mode = 0o644
            ti.mtime = 0
            ti.uid = ti.gid = 0
            ti.uname = ti.gname = ""
            tf.addfile(ti, io.BytesIO(data))
        ti = tarfile.TarInfo("%s/PKG-INFO" % prefix)
        ti.size = len(buf)
        ti.mode = 0o644
        ti.mtime = 0
        tf.addfile(ti, io.BytesIO(buf))
    return path, entries


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--outdir", default=os.path.join(ROOT, "dist"))
    ap.add_argument("--check", action="store_true")
    a = ap.parse_args()
    path, entries = build(a.outdir)
    names = sorted(arc for _, arc in entries)
    if a.check:
        with tarfile.open(path) as tf:
            got = [m.name for m in tf.getmembers() if m.isfile()]
        need = "%s/PKG-INFO" % ("vehicle_ir-%s" % VERSION)
        missing = [n for n in names if n not in got]
        print("   sdist 文件数 = %d ｜ 缺失 = %d ｜ PKG-INFO 在位 = %s" % (
            len(got), len(missing), need in got))
        py = sum(1 for x in got if x.endswith(".py"))
        print("   含 pyproject = %s ｜ .py 文件 = %d ｜ kernel/data = %d ｜ 未打入 tools/tests = %s" % (
            any(x.endswith("pyproject.toml") for x in got), py,
            sum(1 for x in got if "/kernel/data/" in x),
            all("/tools/" not in x and "/tests/" not in x for x in got)))
        return 0 if not missing and need in got else 1
    print("   写出 %s（%d 个文件，%d 字节，sha256=%s）" % (
        os.path.relpath(path, ROOT), len(entries) + 1, os.path.getsize(path),
        hashlib.sha256(open(path, "rb").read()).hexdigest()[:16]))


if __name__ == "__main__":
    main()
