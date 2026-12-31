#!/usr/bin/env python3
"""V2 Conformance Suite runner（零依赖，标准库）。

读 conformance/cases/v1/cases.json，对 kernel/observation_mapper.map_observation
逐例执行，断言 verdict / MAP 码 / missing / frame 子集 / receipt 子集 / 追溯指纹。

退出码 0 = 全部符合。回执刻意不含墙钟：同一代码 + 同一用例集两次运行逐字节相同。
用法：
    python3 tools/conformance_runner.py                # 摘要 + 退出码
    python3 tools/conformance_runner.py --print-summary
    python3 tools/conformance_runner.py --out /tmp/rc.json
    python3 tools/conformance_runner.py --cases-dir <dir>   # 测试负向注入用
"""
from __future__ import annotations

import argparse
import hashlib
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "kernel"))

import observation_mapper as mapper  # noqa: E402  (仓内模块，零依赖门豁免)

SUITE_VERSION = "1.0.0"
DEFAULT_CASES = ROOT / "conformance" / "cases" / "v1"

# 方案 §2.4 测试矩阵的 8 类；类别少于它们 = 覆盖不全，套件自身不合格
REQUIRED_CATEGORIES = {"unit", "coordinate", "time", "missing",
                       "anomaly", "version", "traceability", "safety"}


def _load_cases(cases_dir: Path):
    path = cases_dir / "cases.json"
    doc = json.loads(path.read_text(encoding="utf-8"))
    if doc.get("cases_schema") != "1":
        raise SystemExit("cases_schema 不支持: %r" % doc.get("cases_schema"))
    return doc, path


def _subset_ok(expected: dict, actual: dict) -> list[str]:
    """断言 expected 是 actual 的子集；返回差异描述列表（空 = 通过）。"""
    diffs = []
    for k, v in expected.items():
        if k not in actual:
            diffs.append("缺字段 %s" % k)
        elif isinstance(v, dict) and isinstance(actual[k], dict):
            for k2, v2 in v.items():
                if actual[k].get(k2) != v2:
                    diffs.append("%s.%s 期望 %r 实得 %r" % (k, k2, v2, actual[k].get(k2)))
        elif actual[k] != v:
            diffs.append("%s 期望 %r 实得 %r" % (k, v, actual[k]))
    return diffs


def run_case(case: dict, source_hashes: dict) -> dict:
    cid = case["id"]
    obs = json.loads(json.dumps(case["observation"]))   # 防用例间串改
    kw = dict(case["call"])
    for bool_key in ("require_explicit_health",):
        pass
    # JSON 里没有 float('nan')：字符串 "NaN" 传给 float() 后行为一致，无需特判
    try:
        frame, receipt = mapper.map_observation(obs, **kw)
        verdict = "MAPPED"
        detail = {}
    except mapper.MappingRejected as e:
        verdict = "REJECTED"
        detail = {"code": e.code, "missing": list(e.missing)}

    exp = case["expect"]
    result = {"id": cid, "category": case["category"], "verdict": verdict,
              "expected": exp["verdict"], "ok": True, "diffs": []}

    if verdict != exp["verdict"]:
        result["ok"] = False
        result["diffs"].append("verdict 期望 %s 实得 %s%s" % (
            exp["verdict"], verdict,
            " code=%s" % detail.get("code") if verdict == "REJECTED" else ""))
        return result

    if verdict == "REJECTED":
        if detail["code"] != exp["code"]:
            result["ok"] = False
            result["diffs"].append("code 期望 %s 实得 %s" % (exp["code"], detail["code"]))
        if "missing" in exp and detail["missing"] != exp["missing"]:
            result["ok"] = False
            result["diffs"].append("missing 期望 %s 实得 %s"
                                   % (exp["missing"], detail["missing"]))
        return result

    diffs = []
    diffs += _subset_ok(exp.get("frame_subset", {}), frame)
    diffs += _subset_ok(exp.get("receipt_subset", {}), receipt)
    for absent in exp.get("absent_frame_keys", []):
        if absent in frame:
            diffs.append("%s 应缺席却存在（值 %r）" % (absent, frame[absent]))
    ref = exp.get("same_source_hash_as")
    if ref is not None:
        if ref not in source_hashes:
            diffs.append("same_source_hash_as 指向未知用例 %s" % ref)
        elif source_hashes[ref] != receipt["source_hash"]:
            diffs.append("source_hash 与 %s 不一致（追溯失败）" % ref)
    source_hashes[cid] = receipt["source_hash"]
    if diffs:
        result["ok"] = False
        result["diffs"] = diffs
    return result


def run_suite(cases_dir: Path = DEFAULT_CASES) -> dict:
    doc, path = _load_cases(cases_dir)
    cases = doc["cases"]
    ids = [c["id"] for c in cases]
    if len(set(ids)) != len(ids):
        raise SystemExit("用例 id 重复")
    source_hashes: dict = {}
    results = [run_case(c, source_hashes) for c in cases]

    categories = {c["category"] for c in cases}
    missing_categories = sorted(REQUIRED_CATEGORIES - categories)
    blob = path.read_bytes()
    digest = "sha256:" + hashlib.sha256(blob).hexdigest()

    all_ok = all(r["ok"] for r in results) and not missing_categories
    return {
        "suite_version": SUITE_VERSION,
        "cases_digest": digest,
        "case_count": len(cases),
        "category_count": len(categories),
        "missing_categories": missing_categories,
        "all_conforming": all_ok,
        "results": results,
    }


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description="VehicleIR Conformance Suite runner")
    ap.add_argument("--cases-dir", default=str(DEFAULT_CASES))
    ap.add_argument("--out", default=None, help="回执 JSON 写出路径")
    ap.add_argument("--print-summary", action="store_true")
    args = ap.parse_args(argv)

    receipt = run_suite(Path(args.cases_dir))
    line = json.dumps(receipt, ensure_ascii=False, sort_keys=True)
    if args.out:
        Path(args.out).write_text(line + "\n", encoding="utf-8", newline="\n")
    if args.print_summary:
        n_bad = sum(1 for r in receipt["results"] if not r["ok"])
        print("suite %s | cases %d | digest %s" % (
            receipt["suite_version"], receipt["case_count"],
            receipt["cases_digest"][:19]))
        print("verdict: %s（不符合 %d 例；缺失类别 %s）" % (
            "ALL CONFORMING" if receipt["all_conforming"] else "NON-CONFORMING",
            n_bad, receipt["missing_categories"] or "无"))
        for r in receipt["results"]:
            if not r["ok"]:
                print("  FAIL %s [%s]: %s" % (r["id"], r["category"],
                                              "; ".join(r["diffs"])[:120]))
    return 0 if receipt["all_conforming"] else 1


if __name__ == "__main__":
    sys.exit(main())
