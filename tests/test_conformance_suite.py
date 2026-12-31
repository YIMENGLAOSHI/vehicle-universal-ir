"""V2 Conformance Suite 自身的行为测试。

套件不是文档，是可执行契约：这里的测试保证 runner 本身
（1）对现行实现判"全部符合"；（2）类别覆盖方案 §2.4 的 8 类；
（3）回执确定性；（4）能抓到不符合的实现（否则 runner 只是装饰）。
"""

from __future__ import annotations

import copy
import json
import pathlib
import sys
import tempfile
import unittest

ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))

import conformance_runner as cr  # noqa: E402

CASES = ROOT / "conformance" / "cases" / "v1"
REQUIRED = cr.REQUIRED_CATEGORIES


class TestConformanceSuite(unittest.TestCase):
    def test_current_impl_conforms(self):
        receipt = cr.run_suite(CASES)
        self.assertTrue(
            receipt["all_conforming"],
            "不符合的用例: %s" % [r["id"] for r in receipt["results"] if not r["ok"]])
        self.assertEqual(receipt["case_count"], 21)
        self.assertEqual(receipt["missing_categories"], [])

    def test_categories_cover_plan_matrix(self):
        doc = json.loads((CASES / "cases.json").read_text(encoding="utf-8"))
        categories = {c["category"] for c in doc["cases"]}
        self.assertTrue(REQUIRED <= categories,
                        "方案 §2.4 八类必须全覆盖：缺 %s" % (REQUIRED - categories))
        # mapped 是套件的正路径类（锁定"什么输入必须被接受"），不属于 §2.4 八类
        self.assertEqual(categories, REQUIRED | {"mapped"})

    def test_receipt_is_deterministic(self):
        a = cr.run_suite(CASES)
        b = cr.run_suite(CASES)
        self.assertEqual(json.dumps(a, sort_keys=True), json.dumps(b, sort_keys=True),
                         "回执含墙钟或随机性，违背套件自身的确定性声明")

    def test_runner_detects_wrong_expected_code(self):
        """负向注入：期望码写错 → runner 必须判非符合（判红不了的套件是装饰）。"""
        doc = json.loads((CASES / "cases.json").read_text(encoding="utf-8"))
        bad = copy.deepcopy(doc)
        for c in bad["cases"]:
            if c["id"] == "C05-missing-accel-no-previous":
                c["expect"]["code"] = "MAP4"      # 真实为 MAP3
        with tempfile.TemporaryDirectory() as td:
            d = pathlib.Path(td)
            (d / "cases.json").write_text(json.dumps(bad, ensure_ascii=False),
                                          encoding="utf-8")
            receipt = cr.run_suite(d)
        self.assertFalse(receipt["all_conforming"])
        failed = [r for r in receipt["results"] if not r["ok"]]
        self.assertEqual([r["id"] for r in failed], ["C05-missing-accel-no-previous"])
        self.assertTrue(any("code" in s for s in failed[0]["diffs"]))

    def test_runner_detects_broken_mapper_via_missing_subset(self):
        """负向注入：MAPPED 用例的 frame_subset 值写错 → 必须判非符合。"""
        doc = json.loads((CASES / "cases.json").read_text(encoding="utf-8"))
        bad = copy.deepcopy(doc)
        for c in bad["cases"]:
            if c["id"] == "C18-mapped-implicit-health":
                c["expect"]["frame_subset"]["speed_mps"] = 99.0
        with tempfile.TemporaryDirectory() as td:
            d = pathlib.Path(td)
            (d / "cases.json").write_text(json.dumps(bad, ensure_ascii=False),
                                          encoding="utf-8")
            receipt = cr.run_suite(d)
        self.assertFalse(receipt["all_conforming"])

    def test_traceability_case_references_known_case(self):
        doc = json.loads((CASES / "cases.json").read_text(encoding="utf-8"))
        ids = {c["id"] for c in doc["cases"]}
        for c in doc["cases"]:
            ref = c["expect"].get("same_source_hash_as")
            if ref is not None:
                self.assertIn(ref, ids, "%s 的追溯引用指向不存在的用例" % c["id"])


if __name__ == "__main__":
    unittest.main()
