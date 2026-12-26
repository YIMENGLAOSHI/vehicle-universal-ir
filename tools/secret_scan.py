#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""secret_scan.py — 凭据与本机信息泄漏扫描（提交前门）。

触发背景：本轮治理中确有凭据进入过对话与工具参数。事后轮换只能由所有者做，
但**防止它进仓库**可以是机器门，所以放在这里而不是写在文档里。

扫描对象：`git ls-files`（只扫已跟踪文件，不碰工作区临时件）。
两类结果：
  · CRITICAL：真实凭据形态（PyPI token / GitHub PAT / 私钥 / 各类云密钥）→ 直接失败；
  · NOTICE：本机绝对路径（`C:\\Users\\xxx`、`/home/xxx`）→ 不失败但必须知情，
    因为公开页面里留本机路径会泄露用户名与目录结构。
"""
from __future__ import annotations
import os
import re
import subprocess
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))

CRITICAL = [
    ("PyPI API token", re.compile(r"pypi-[A-Za-z0-9_\-]{40,}")),
    ("GitHub token", re.compile(r"gh[pousr]_[A-Za-z0-9]{36,}")),
    ("GitHub 经典 PAT(40hex)", re.compile(r"(?<![0-9a-f])[0-9a-f]{40}(?![0-9a-f])")),
    ("私钥", re.compile(r"-----BEGIN [A-Z ]*PRIVATE KEY-----")),
    ("AWS access key", re.compile(r"AKIA[0-9A-Z]{16}")),
    ("Slack token", re.compile(r"xox[abprs]-[A-Za-z0-9-]{10,}")),
    ("Bearer 硬编码", re.compile(r"(?i)\bBearer\s+[A-Za-z0-9_\-\.]{32,}")),
    ("密码字面量", re.compile(r"(?i)^(password|passwd|secret)\s*[:=]\s*\S{6,}", re.M)),
]
NOTICE = [
    ("Windows 用户绝对路径", re.compile(r"[A-Za-z]:\\\\Users\\\\[^\\\\\s\"']+|[A-Za-z]:\\Users\\\w+")),
    ("POSIX home 绝对路径", re.compile(r"/home/[a-z0-9._-]{3,}/")),
]
SKIP_EXT = {".lock"}
BINARY_HINT = (".png", ".jpg", ".jpeg", ".gif", ".pdf", ".zip", ".gz", ".whl", ".lean",
               ".mid", ".flac", ".wav", ".docx", ".xlsx", ".pptx")

# 40 位十六进制在数据文件里合法（sha256 前缀、commit 号），需要白名单避免误杀
HEX_OK_DIRS = ("conformance/", "receipts/", "training/artifacts/", "artifacts/",
               "docs/papers/")


def tracked_files():
    out = subprocess.run(["git", "ls-files"], cwd=ROOT, capture_output=True,
                         text=True, encoding="utf-8", errors="replace")
    return [f for f in out.stdout.splitlines() if f]


def main():
    crit, notice = [], []
    for rel in tracked_files():
        if rel.endswith(BINARY_HINT) or rel.endswith(".pack"):
            continue
        path = os.path.join(ROOT, rel.replace("/", os.sep))
        if not os.path.isfile(path):
            continue
        try:
            txt = open(path, encoding="utf-8", errors="ignore").read()
        except OSError:
            continue
        for name, pat in CRITICAL:
            for m in pat.finditer(txt):
                frag = m.group(0)
                if name.startswith("GitHub 经典 PAT") and (
                        rel.startswith(HEX_OK_DIRS) or "sha" in frag.lower()):
                    continue
                if name.startswith("Bearer") and "$" in frag:
                    continue
                line = txt[:m.start()].count("\n") + 1
                crit.append("%s:%d %s -> %s…" % (rel, line, name, frag[:14]))
        for name, pat in NOTICE:
            m = pat.search(txt)
            if m:
                line = txt[:m.start()].count("\n") + 1
                notice.append("%s:%d %s" % (rel, line, name))

    print("   扫描 %d 个已跟踪文件" % len(tracked_files()))
    for c in crit[:12]:
        print("   [CRITICAL]", c)
    for n in notice[:8]:
        print("   [NOTICE]", n)
    if len(crit) > 12:
        print("   … 另有 %d 处 CRITICAL" % (len(crit) - 12))
    if crit:
        print("   结论：发现凭据形态内容，必须移除并轮换后再提交")
        return 1
    if notice:
        print("   结论：无凭据；但有本机路径，公开页面前请清理（不阻断）")
        return 0
    print("   结论：干净（无凭据、无本机绝对路径）")
    return 0


if __name__ == "__main__":
    sys.exit(main())
