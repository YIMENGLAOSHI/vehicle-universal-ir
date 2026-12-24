#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""vehicle_check.py — VehicleIR 契约校验器（零第三方依赖，含语义层）。

用法::
    python tools/vehicle_check.py selftest
    python tools/vehicle_check.py check <profile|frame|verdict|command>.json

支持 draft 2020-12 子集：type/enum/const/required/properties/additionalProperties/
items/minItems/minLength/minimum/maximum/exclusiveMinimum/patternProperties 不需要。
语义层规则：HON1/HON2/SLOW1/ARB1（内核运行时规则 AGE1/PHYS1/K1/ENV1 在 tests/）。
"""
from __future__ import annotations

import argparse
import json
import os
import re
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SCHEMAS = {
    "profile": os.path.join(ROOT, "schemas", "vehicle_profile.v0.1.schema.json"),
    "frame": os.path.join(ROOT, "schemas", "sensor_frame.v0.1.schema.json"),
    "verdict": os.path.join(ROOT, "schemas", "physics_verdict.v0.1.schema.json"),
    "command": os.path.join(ROOT, "schemas", "actuation_command.v0.1.schema.json"),
}
VECTORS = os.path.join(ROOT, "conformance", "vectors.json")

LABELS = {
    "BASE": "基础结构（type/required/enum/min/max）",
    "HON1": "裁决必须出自确定性内核且 no_llm=true（大模型不进快车道）",
    "HON2": "v0.1 档案必须 sim_only=true（未上目标硬件，不得假装实车）",
    "SLOW1": "慢车道建议禁止携带执行字段，且必须为模板化短句",
    "ARB1": "fast_override 必须引用可追溯的裁决 ID",
}


def _type_ok(v, t):
    if t == "object":
        return isinstance(v, dict)
    if t == "array":
        return isinstance(v, list)
    if t == "string":
        return isinstance(v, str)
    if t == "integer":
        return isinstance(v, int) and not isinstance(v, bool)
    if t == "number":
        return isinstance(v, (int, float)) and not isinstance(v, bool)
    if t == "boolean":
        return isinstance(v, bool)
    if t == "null":
        return v is None
    return True


class Validator:
    def validate(self, value, schema, path="$"):
        errs = []
        t = schema.get("type")
        if t is not None:
            types = t if isinstance(t, list) else [t]
            if not any(_type_ok(value, x) for x in types):
                errs.append((path, "BASE", "期望类型 %s，实际 %s" % (types, type(value).__name__)))
                return errs
        if "const" in schema and value != schema["const"]:
            errs.append((path, "BASE", "必须等于 %r" % (schema["const"],)))
        if "enum" in schema and value not in schema["enum"]:
            errs.append((path, "BASE", "必须是 %s 之一" % (schema["enum"],)))
        if isinstance(value, str):
            if "minLength" in schema and len(value) < schema["minLength"]:
                errs.append((path, "BASE", "长度 < %d" % schema["minLength"]))
        if isinstance(value, (int, float)) and not isinstance(value, bool):
            if "minimum" in schema and value < schema["minimum"]:
                errs.append((path, "BASE", "< 最小值 %s" % schema["minimum"]))
            if "maximum" in schema and value > schema["maximum"]:
                errs.append((path, "BASE", "> 最大值 %s" % schema["maximum"]))
            if "exclusiveMinimum" in schema and value <= schema["exclusiveMinimum"]:
                errs.append((path, "BASE", "<= 排他下界 %s" % schema["exclusiveMinimum"]))
        if isinstance(value, list):
            if "minItems" in schema and len(value) < schema["minItems"]:
                errs.append((path, "BASE", "元素数 < %d" % schema["minItems"]))
            if "items" in schema:
                for i, it in enumerate(value):
                    errs.extend(self.validate(it, schema["items"], "%s[%d]" % (path, i)))
        if isinstance(value, dict):
            for k in schema.get("required", []):
                if k not in value:
                    errs.append((path, "BASE", "缺 required 键 %r" % k))
            props = schema.get("properties", {})
            ap = schema.get("additionalProperties", True)
            if ap is False:
                for k in value:
                    if k not in props:
                        errs.append(("%s.%s" % (path, k), "BASE", "未知字段被拒绝"))
            for k, v in value.items():
                if k in props:
                    errs.extend(self.validate(v, props[k], "%s.%s" % (path, k)))
                elif isinstance(ap, dict):
                    errs.extend(self.validate(v, ap, "%s.%s" % (path, k)))
        return errs


def semantic(kind, data):
    errs = []
    if kind == "verdict":
        if data.get("computed_by") != "deterministic_kernel" or data.get("no_llm") is not True:
            errs.append(("$", "HON1", "裁决必须 computed_by=deterministic_kernel 且 no_llm=true"))
    if kind == "profile":
        if data.get("sim_only") is not True:
            errs.append(("$.sim_only", "HON2", "v0.1 档案必须显式 sim_only=true"))
    if kind == "command":
        if data.get("lane") == "slow_advice":
            if data.get("payload"):
                errs.append(("$.payload", "SLOW1",
                             "慢车道建议携带执行字段 %s" % sorted(data["payload"])))
            if not (data.get("advisory_text") or "").strip():
                errs.append(("$.advisory_text", "SLOW1", "慢车道建议缺模板化文本"))
        if data.get("lane") == "fast_override":
            ref = data.get("verdict_ref") or ""
            if not re.match(r"^urn:vehicle-ir:verdict:[0-9a-f]{16}$", ref):
                errs.append(("$.verdict_ref", "ARB1",
                             "fast_override 必须引用 urn:vehicle-ir:verdict:<16hex> 格式的裁决"))
    return errs


def load_schema(kind):
    return json.load(open(SCHEMAS[kind], encoding="utf-8"))


def check_one(data, schema):
    try:
        return Validator().validate(data, schema)
    except Exception as e:                     # 畸形输入不炸进程
        return [("$", "BASE", "内部校验异常 %s: %s" % (type(e).__name__, e))]


def sniff_kind(data):
    ks = set(data.keys())
    if "actuators" in ks:
        return "profile"
    if "obstacle" in ks or "age_budget_ms" in ks:
        return "frame"
    if "severity" in ks:
        return "verdict"
    if "lane" in ks:
        return "command"
    return None


def cmd_check(args):
    bad = 0
    for f in args.files:
        data = json.load(open(f, encoding="utf-8"))
        kind = args.kind or sniff_kind(data)
        if kind is None:
            print("[FAIL] %s 无法识别类型" % f)
            bad += 1
            continue
        errs = check_one(data, load_schema(kind)) + semantic(kind, data)
        if errs:
            bad += 1
            print("[FAIL] %s (%s)" % (f, kind))
            for path, rule, msg in errs[:10]:
                print("       %s [%s] %s" % (path, rule, msg))
        else:
            print("[PASS] %s (%s)" % (f, kind))
    print("SUMMARY %d passed, %d failed, %d total" % (len(args.files) - bad, bad, len(args.files)))
    return 1 if bad else 0


def cmd_selftest(_args):
    vectors = json.load(open(VECTORS, encoding="utf-8"))
    schemas = {k: load_schema(k) for k in SCHEMAS}
    npass = nfail = 0
    for v in vectors:
        kind = v["schema"]
        errs = check_one(v["instance"], schemas[kind]) + semantic(kind, v["instance"])
        rules = {r for _, r, _ in errs}
        if v["expect"] == "valid":
            ok = not errs
            detail = "" if ok else "意外被拒: %s" % (errs[0][2][:64],)
        else:
            want = v["violates"]
            ok = bool(errs) and want in rules
            detail = "" if ok else ("未拦截" if not errs
                                    else "拦下了但原因是 %s，期望 %s" % (sorted(rules), want))
        if ok:
            npass += 1
            print("[PASS] %-36s (%s/%s)" % (v["id"], kind, v["expect"]))
        else:
            nfail += 1
            print("[FAIL] %-36s %s" % (v["id"], detail))
    print("SUMMARY %d/%d 黄金向量通过（valid %d / invalid %d）"
          % (npass, npass + nfail,
             sum(1 for x in vectors if x["expect"] == "valid"),
             sum(1 for x in vectors if x["expect"] != "valid")))
    return 1 if nfail else 0


def main():
    ap = argparse.ArgumentParser(prog="vehicle-check")
    sub = ap.add_subparsers(dest="cmd", required=True)
    c = sub.add_parser("check")
    c.add_argument("files", nargs="+")
    c.add_argument("--kind", choices=sorted(SCHEMAS), default=None)
    sub.add_parser("selftest")
    a = ap.parse_args()
    return cmd_selftest(a) if a.cmd == "selftest" else cmd_check(a)


if __name__ == "__main__":
    sys.exit(main())
