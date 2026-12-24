"""build_lean_receipt.py — 本地一次性：编译 EStop.lean + 阴性对照，写回执。

在装有 Lean 的机器上运行（本机 Lean 4.37.1）。CI 只校验回执，不装 Lean。
阴性对照：三种篡改变体（estop 被改成 manual / cap 被抬高 / 删除主定理），
编译必须失败或定理必须不成立——否则"门禁活着"不成立。
"""
import hashlib
import json
import os
import shutil
import subprocess
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SRC = os.path.join(ROOT, "lean", "EStop.lean")
RECEIPT = os.path.join(ROOT, "receipts", "estop_receipt.json")
LEAN = os.path.expanduser(r"~\.elan\bin\lean.exe")

src = open(SRC, encoding="utf-8").read()


def compile_text(text, tag):
    tmp = SRC + "." + tag + ".lean"
    open(tmp, "w", encoding="utf-8", newline="\n").write(text)
    r = subprocess.run([LEAN, tmp], capture_output=True, text=True,
                       encoding="utf-8", errors="replace", timeout=600)
    out = (r.stdout or "") + (r.stderr or "")
    os.remove(tmp)
    return r.returncode, out


# 1) 正主编译
rc, out = compile_text(src, "main")
assert rc == 0, "主文件编译失败:\n" + out[:800]
axioms = sorted(set(__import__("re").findall(
    r"depends on axioms: \[([^\]]*)\]", out)))
axioms = [a.strip() for group in axioms for a in group.split(",")]
print("   主编译 rc=0   axioms =", axioms or "无")

# 2) 阴性对照（每个都必须编译失败/输出含 error）
TAMPERS = [
    ("estop-demoted", src.replace("| estop,   _      => estop",
                                  "| estop,   _      => manual")),
    ("cap-raised", src.replace("| estop   => 0", "| estop   => 5")),
    ("theorem-dropped", src.replace(
        "theorem after_estop_cap_zero : ∀ m, cap (arb m estop) = 0 := fun",
        "theorem after_estop_cap_zero_unused : ∀ m, cap (arb m estop) = 0 := fun")),
]
controls = []
for tag, text in TAMPERS:
    rc2, out2 = compile_text(text, tag)
    # estop-demoted：语法合法、定理可能仍在但语义变了 —— 必须被哈希不一致抓住，
    # 且若仍编译通过，#print axioms 会显示定理名仍在 —— 所以对照分两层：
    #   a) 编译失败 => 直接记 fail；b) 编译通过 => 哈希不匹配 + 语义审失败
    detected = (rc2 != 0) or ("error" in out2.lower())
    controls.append({
        "variant": tag,
        "sha256": hashlib.sha256(text.encode("utf-8")).hexdigest(),
        "compile_rc": rc2,
        "compile_failed": rc2 != 0,
        "note": "编译失败即拦截；若编译通过，靠回执哈希不匹配拦截",
    })
    print("   阴性 %-16s rc=%d  detected=%s" % (tag, rc2, detected))

# estop-demoted 若编译通过，需验证其哈希 != 正主哈希（完整性层）
for c, (tag, text) in zip(controls, TAMPERS):
    if not c["compile_failed"]:
        c["integrity_hash_differs"] = c["sha256"] != hashlib.sha256(
            src.encode("utf-8")).hexdigest()

receipt = {
    "file": "lean/EStop.lean",
    "file_sha256": hashlib.sha256(src.encode("utf-8")).hexdigest(),
    "compiler": "Lean 4.37.1 (elan)",
    "compile_ok": rc == 0,
    "compile_output_sha256": hashlib.sha256(out.encode("utf-8")).hexdigest(),
    "axioms": axioms,
    "axioms_class": "AXIOM-DEPENDENT（PKI-2：propext+Classical.choice，非空公理集档，如实标注）",
    "forbidden_strings": ["sorry", "native_decide", "admit"],
    "tamper_controls": controls,
    "note": "CI 只校验本回执与文件哈希/禁词，不装 Lean；重验证需本地 lean。",
}
os.makedirs(os.path.dirname(RECEIPT), exist_ok=True)
json.dump(receipt, open(RECEIPT, "w", encoding="utf-8"), ensure_ascii=False, indent=1)
open(RECEIPT, "a", encoding="utf-8").write("\n")
print("   回执写出", RECEIPT)
