#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""verify_lean.py — CI 侧 Lean 回执校验（不装 Lean）。

校验四层：
  1. 完整性：当前 lean/EStop.lean 的 sha256 == 回执记录；
  2. 禁词：无 sorry / native_decide / admit；
  3. 编译事实：回执 compile_ok=true 且编译输出哈希在案；
  4. 阴性对照在案：至少 3 个篡改变体且全部 compile_failed=true。
任何一项不过 → exit 1。
"""
from __future__ import annotations

import hashlib
import json
import os
import re
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SRC = os.path.join(ROOT, "lean", "EStop.lean")
RECEIPT = os.path.join(ROOT, "receipts", "estop_receipt.json")


def main():
    receipt = json.load(open(RECEIPT, encoding="utf-8"))
    src = open(SRC, encoding="utf-8").read()
    n = 0

    def ck(cond, msg):
        nonlocal n
        assert cond, "FAIL: " + msg
        n += 1

    ck(hashlib.sha256(src.encode("utf-8")).hexdigest() == receipt["file_sha256"],
       "文件哈希与回执不符（被篡改或回执过期）")
    # 剥掉注释后再查禁词（正文注明『无 sorry』这类说明不应误伤）
    code = re.sub(r'/-.*?-/', ' ', src, flags=re.S)
    code = re.sub(r"--[^\n]*", " ", code)
    for w in receipt["forbidden_strings"]:
        ck(w not in code, "禁词 %s 出现在源代码（注释除外）" % w)
    ck(receipt["compile_ok"] is True, "回执记录编译未通过")
    ck("compile_output_sha256" in receipt and receipt["compile_output_sha256"],
       "编译输出哈希在案（本地可复算，CI 只验在案）")
    ck(receipt["axioms_class"].startswith("AXIOM-DEPENDENT"),
       "公理口径必须如实标注（PKI-2）")
    tc = receipt["tamper_controls"]
    ck(len(tc) >= 3 and all(c["compile_failed"] for c in tc),
       "阴性对照不足或存在未拦截的篡改变体")
    ck(all(c["sha256"] != receipt["file_sha256"] for c in tc),
       "篡改变体哈希与正主相同（对照无效）")
    print("verify_lean: %d/%d 回执校验通过（完整性/禁词/编译事实/阴性对照在案；"
          "axioms=%s）" % (n, n, ",".join(receipt["axioms"])))
    return 0


if __name__ == "__main__":
    sys.exit(main())
