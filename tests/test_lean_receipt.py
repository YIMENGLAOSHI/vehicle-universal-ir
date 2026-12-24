#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""tests/test_lean_receipt.py — Lean 回执校验（CI 不装 Lean，只验回执）。"""
import json
import os
import sys
import unittest

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "tools"))

import verify_lean  # noqa: E402


class TestLeanReceipt(unittest.TestCase):

    def test_receipt_passes(self):
        self.assertEqual(verify_lean.main(), 0)

    def test_no_forbidden_strings_in_code(self):
        src = open(os.path.join(ROOT, "lean", "EStop.lean"), encoding="utf-8").read()
        import re
        code = re.sub(r"/-.*?-/", " ", src, flags=re.S)
        code = re.sub(r"--[^\n]*", " ", code)
        for w in ("sorry", "native_decide", "admit"):
            self.assertNotIn(w, code)

    def test_axioms_honestly_labeled(self):
        """PKI-2：依赖非空公理必须如实标注，不得混称空公理集。"""
        receipt = json.load(open(os.path.join(ROOT, "receipts",
                                              "estop_receipt.json"),
                                 encoding="utf-8"))
        self.assertTrue(receipt["axioms_class"].startswith("AXIOM-DEPENDENT"))
        self.assertIn("propext", receipt["axioms"])


if __name__ == "__main__":
    unittest.main()
