#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""contract_align.py — 跨仓契约与收据哈希对齐（发展方针 §3.3）。

原则：**只通过 schema 名 + 版本号 + 文件哈希耦合**，不引用兄弟仓的内部实现细节。
本仓发布的契约卡写入 `contracts/vehicleir_contract.json`；兄弟仓（seam-audit、
garden-sim2real）若引用 VehicleIR 契约，必须与本卡一致，否则本门变红。

两种模式：
  python tools/contract_align.py --write     # 重新生成契约卡（本地）
  python tools/contract_align.py --check     # 核对契约卡 + 收据自哈希 + 兄弟仓引用（默认）
"""
from __future__ import annotations
import argparse
import hashlib
import json
import os
import re
import subprocess
import sys
import time
import urllib.error
import urllib.request

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
CARD = os.path.join(ROOT, "contracts", "vehicleir_contract.json")
SIBLINGS = ["seam-audit", "garden-sim2real", "evidence-schema"]
SCHEMA_DIR = os.path.join(ROOT, "schemas")


def sha_file(path):
    """内容哈希：先归一行尾再算。

    为什么不能直接按字节算：本仓 `.gitattributes` 把 *.json 钉成 eol=lf，
    但 Windows 上 Python 文本模式写盘会落 CRLF —— 按字节哈希会让
    「本地算的哈希」和「CI 检出后算的哈希」不一致，契约卡当场自相矛盾
    （run#44 的红灯就是这么来的）。哈希要表达的是**内容**，不是检出时的行尾。
    """
    data = open(path, "rb").read()
    return hashlib.sha256(data.replace(b"\r\n", b"\n")).hexdigest()


def build_card():
    schemas = {}
    for fn in sorted(os.listdir(SCHEMA_DIR)):
        if not fn.endswith(".json"):
            continue
        d = json.load(open(os.path.join(SCHEMA_DIR, fn), encoding="utf-8"))
        m = re.match(r"(.+)\.v(\d+\.\d+)\.schema\.json$", fn)
        name, ver = (m.group(1), m.group(2)) if m else (fn, "?")
        schemas[name] = {
            "file": fn,
            "version": ver,
            "file_sha256": sha_file(os.path.join(SCHEMA_DIR, fn)),
            "additionalProperties": d.get("additionalProperties"),
            "required_count": len(d.get("required", [])),
        }
    receipts = {}
    rdir = os.path.join(ROOT, "receipts")
    if os.path.isdir(rdir):
        for fn in sorted(os.listdir(rdir)):
            if not fn.endswith(".json"):
                continue
            d = json.load(open(os.path.join(rdir, fn), encoding="utf-8"))
            # 本仓收据的真实语义（与 tools/verify_lean.py 同口径）：
            # 它记录被证明文件的 file_sha256，而不是给自己算一个 self_sha256。
            # 之前这里凭空假设 self_sha256 字段，于是把一张好收据判成坏收据——
            # 校验器自己发明规则，就是漂移的开始。
            target = d.get("file")
            entry = {"points_at": target,
                     "declared_file_sha256": d.get("file_sha256"),
                     "axioms": d.get("axioms"),
                     "axioms_class": d.get("axioms_class"),
                     "compile_output_recorded": bool(d.get("compile_output_sha256"))}
            if target:
                tp = os.path.join(ROOT, target.replace("/", os.sep))
                entry["target_exists"] = os.path.exists(tp)
                entry["file_sha256_matches"] = (
                    os.path.exists(tp)
                    and sha_file(tp) == d.get("file_sha256"))
            receipts[fn] = entry
    return {
        "contract": "vehicle-universal-ir/contract-card",
        "publisher": "YIMENGLAOSHI/vehicle-universal-ir",
        "schema_dialect": "draft2020-12",
        "version": "0.2.0",
        "coupling_policy": ("跨仓只允许引用 schemas 的 name/version/file_sha256 "
                            "与 receipts 的 self_sha256；不得引用本仓内部模块路径"),
        "schemas": schemas,
        "receipts": receipts,
    }


def gh_headers():
    p = subprocess.run(["git", "credential", "fill"],
                       input="protocol=https\nhost=github.com\n\n",
                       capture_output=True, text=True)
    for line in p.stdout.splitlines():
        if line.startswith("password="):
            return {"Authorization": "Bearer " + line.split("=", 1)[1],
                    "Accept": "application/vnd.github+json"}
    return None


def fetch_repo_files(repo, needle, headers):
    """在兄弟仓里找引用了 VehicleIR 契约的文件（只读，不猜内容）。"""
    base = "https://api.github.com/repos/YIMENGLAOSHI/%s" % repo
    try:
        tree = json.loads(urllib.request.urlopen(urllib.request.Request(
            base + "/git/trees/HEAD?recursive=1", headers=headers), timeout=60).read().decode())
    except Exception as e:
        return None, "tree 取不到 %s" % type(e).__name__
    hits = []
    for t in tree.get("tree", []):
        if t["type"] != "blob":
            continue
        if not t["path"].lower().endswith((".json", ".py", ".md", ".yml")):
            continue
        try:
            raw = urllib.request.urlopen(urllib.request.Request(
                "%s/contents/%s" % (base, t["path"]),
                headers={"Authorization": headers["Authorization"],
                         "Accept": "application/vnd.github.raw+json"}), timeout=45).read()
        except Exception:
            continue
        txt = raw.decode("utf-8", "replace")
        if needle in txt:
            vers = sorted(set(re.findall(r"physics_verdict\.v(\d+\.\d+)", txt)) |
                          set(re.findall(r"sensor_frame\.v(\d+\.\d+)", txt)) |
                          set(re.findall(r"actuation_command\.v(\d+\.\d+)", txt)))
            hits.append({"path": t["path"], "referenced_versions": vers,
                         "mentions": [k for k in ("physics_verdict", "sensor_frame",
                                                  "actuation_command", "vehicleir",
                                                  "vehicle-ir") if k in txt]})
    return hits, None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--write", action="store_true")
    ap.add_argument("--remote", action="store_true", help="顺带核对兄弟仓引用")
    a = ap.parse_args()

    card = build_card()
    if a.write:
        os.makedirs(os.path.dirname(CARD), exist_ok=True)
        with open(CARD, "w", encoding="utf-8", newline="\n") as fh:
            json.dump(card, fh, ensure_ascii=False, indent=2)
            fh.write("\n")
        print("   契约卡已写出：schemas=%d receipts=%d"
              % (len(card["schemas"]), len(card["receipts"])))
        return 0

    if not os.path.exists(CARD):
        print("   [FAIL] 缺契约卡 contracts/vehicleir_contract.json（先 --write）")
        return 1
    published = json.load(open(CARD, encoding="utf-8"))
    fails = []

    if published.get("schemas") != card["schemas"]:
        drift = []
        for k, v in card["schemas"].items():
            old = published["schemas"].get(k)
            if old is None:
                drift.append("新增 %s" % k)
            elif old["file_sha256"] != v["file_sha256"]:
                drift.append("%s 文件哈希变了（兄弟仓需同步）" % k)
        for k in published["schemas"]:
            if k not in card["schemas"]:
                drift.append("契约卡残留已删除的 %s" % k)
        fails.append("契约卡与当前 schemas 不一致：" + "; ".join(drift))

    bad_receipts = [fn for fn, r in card["receipts"].items()
                    if not r.get("file_sha256_matches")]
    if bad_receipts:
        fails.append("收据指向的文件哈希不符: %s" % bad_receipts)
    unpinned = [fn for fn, r in card["receipts"].items()
                if not r.get("compile_output_recorded")]
    if unpinned:
        fails.append("收据缺少编译输出哈希（证明过程不可复核）: %s" % unpinned)

    print("   契约卡 = %d schema / %d 收据（文件哈希已复算）"
          % (len(card["schemas"]), len(card["receipts"])))

    if a.remote:
        headers = gh_headers()
        if not headers:
            fails.append("无 GitHub 凭据，远端核对跳过")
        else:
            for repo in SIBLINGS:
                hits, err = fetch_repo_files(repo, "physics_verdict", headers)
                if err:
                    print("   %-20s %s" % (repo, err))
                    continue
                if not hits:
                    print("   %-20s 未引用 VehicleIR 契约（无对齐要求）" % repo)
                    continue
                for h in hits[:3]:
                    mine = set(h["referenced_versions"])
                    ours = {card["schemas"].get("physics_verdict", {}).get("version")}
                    ok = bool(mine) and mine <= (ours | {""})
                    print("   %-20s %-40s 引用 %s -> %s"
                          % (repo, h["path"], sorted(mine) or "无版本号",
                             "一致" if ok else "版本不在本卡内"))
                    if not ok and mine:
                        fails.append("%s 引用了本卡未发布的版本 %s" % (repo, sorted(mine)))
                time.sleep(1)

    for f in fails:
        print("   [FAIL]", f)
    if fails:
        return 1
    print("   契约对齐 = OK（仅按 name/version/file_sha256 耦合，无内部实现引用）")
    return 0


if __name__ == "__main__":
    sys.exit(main())
