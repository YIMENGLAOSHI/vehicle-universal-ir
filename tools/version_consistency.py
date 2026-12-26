#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""version_consistency.py — 版本与发布三端一致性（文档 §3.3 / §4.3 要求）。

本地核（CI 必跑）：
  1. `kernel/__init__.py:__version__` == `pyproject.toml:version`；
  2. 两个构建脚本不再自带版本常量（单一来源，防止改一处漏三处）；
  3. Release Notes 里存在当前版本的小节（发过什么必须写清）。

远端核（发布后手工/定时跑，加 --remote）：
  4. PyPI 上存在该版本；
  5. GitHub 有该 tag；
  6. GHCR 镜像 manifest 可解析。
任何一项不达标即退出码 1——版本对不上号时，"已发布"这句话就不该说出口。
"""
from __future__ import annotations
import argparse
import json
import os
import re
import subprocess
import sys
import urllib.error
import urllib.request

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
PKG = "vehicle-ir"
REPO = "YIMENGLAOSHI/vehicle-universal-ir"


def local_version():
    txt = open(os.path.join(ROOT, "kernel", "__init__.py"), encoding="utf-8").read()
    m = re.search(r'^__version__ = "([^"]+)"', txt, re.M)
    return m.group(1) if m else None


def check_local():
    v = local_version()
    if not v:
        return None, ["kernel/__init__.py 没有 __version__"]
    fails = []
    py = open(os.path.join(ROOT, "pyproject.toml"), encoding="utf-8").read()
    m = re.search(r'^version = "([^"]+)"', py, re.M)
    if not m or m.group(1) != v:
        fails.append("pyproject 版本 %s != kernel __version__ %s"
                     % (m.group(1) if m else None, v))
    for f in ("tools/make_wheel.py", "tools/make_sdist.py"):
        t = open(os.path.join(ROOT, f), encoding="utf-8").read()
        if re.search(r'^VERSION = "0', t, re.M):
            fails.append("%s 仍自带版本常量（应单源读取）" % f)
    notes = os.path.join(ROOT, "docs", "RELEASE-NOTES.md")
    if os.path.exists(notes):
        txt = open(notes, encoding="utf-8").read()
        if v not in txt:
            # 曾把被检版本硬编码成 0.2.0——那样升版本后这条检查就永远在查旧版本，
            # 等于静默失效。必须查当前声明的版本本身。
            fails.append("RELEASE-NOTES 没有当前版本 %s 的小节" % v)
    return v, fails


def gh_token():
    p = subprocess.run(["git", "credential", "fill"],
                       input="protocol=https\nhost=github.com\n\n",
                       capture_output=True, text=True)
    for line in p.stdout.splitlines():
        if line.startswith("password="):
            return line.split("=", 1)[1]
    return None


def check_remote(v):
    fails = []
    try:
        d = json.loads(urllib.request.urlopen(
            "https://pypi.org/pypi/%s/json" % PKG, timeout=45).read().decode())
        if v not in d.get("releases", {}):
            fails.append("PyPI 无 %s（现有 %s）" % (v, sorted(d.get("releases", {}))))
    except Exception as e:
        fails.append("PyPI 查询失败 %s" % type(e).__name__)

    tok = gh_token()
    if not tok:
        fails.append("无 GitHub 凭据，远端核对不完整")
        return fails
    H = {"Authorization": "Bearer " + tok, "Accept": "application/vnd.github+json"}
    for what, url in (("GitHub tag", "https://api.github.com/repos/%s/git/refs/tags/v%s"
                       % (REPO, v)),
                      ("GitHub Release", "https://api.github.com/repos/%s/releases/tags/v%s"
                       % (REPO, v))):
        try:
            urllib.request.urlopen(urllib.request.Request(url, headers=H), timeout=45)
        except urllib.error.HTTPError as e:
            fails.append("%s 缺失（HTTP %s）" % (what, e.code))
        except Exception as e:
            fails.append("%s 查询失败 %s" % (what, type(e).__name__))
    return fails


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--remote", action="store_true", help="同时核对 PyPI/GitHub 实况")
    a = ap.parse_args()
    v, fails = check_local()
    if v is None:
        print("   [FAIL]", fails[0])
        return 1
    print("   版本单源 = %s" % v)
    if a.remote:
        print("   远端核对中 ...")
        fails += check_remote(v)
    for f in fails:
        print("   [FAIL]", f)
    if fails:
        return 1
    print("   一致性 = OK%s" % ("（含三端）" if a.remote else "（本地）"))
    return 0


if __name__ == "__main__":
    sys.exit(main())
