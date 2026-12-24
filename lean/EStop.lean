/- EStop.lean — 急停优先级小核（无 mathlib / 无 sorry / 无 native_decide）

迁移自 proof-kernel-m0 的"小体积、边界清晰的离散安全决策核"方法：
  * 裁决权优先级：estop > degrade > auto > manual；
  * `arb requested current` 返回两者中优先级更高者 —— 急停无论从哪个方向进来都赢；
  * `cap` 各模式的限速（estop = 0）；
  * 主定理：任何模式与 estop 仲裁后，限速必为 0 —— "急停之后车必须停下"的机器化。

公理口径（PKI-2，如实记录）：#print axioms 报告依赖 [propext, Classical.choice]，
按台账惯例标注 **AXIOM-DEPENDENT**，不与空公理集档混称；#print 输出哈希记入回执。

改动纪律：本文件一经编译验证即冻结，sha256 记入 receipts/estop_receipt.json；
任何篡改（包括把 estop 改小）都会导致回执校验失败（见 tools/verify_lean.py）。
-/

inductive Mode | manual | auto | degrade | estop
open Mode

def cap : Mode → Nat
  | manual  => 25
  | auto    => 20
  | degrade => 10
  | estop   => 0

/-- 仲裁：返回优先级更高（限速更严）的模式。estop 双向都赢。 -/
def arb : Mode → Mode → Mode
  | estop,   _      => estop
  | _,       estop  => estop
  | degrade, _      => degrade
  | _,       degrade=> degrade
  | auto,    _      => auto
  | _,       auto   => auto
  | manual,  manual => manual

theorem estop_wins_left : ∀ m, arb estop m = estop := fun
  | .manual  => rfl
  | .auto    => rfl
  | .degrade => rfl
  | .estop   => rfl

theorem estop_wins_right : ∀ m, arb m estop = estop := fun
  | .manual  => rfl
  | .auto    => rfl
  | .degrade => rfl
  | .estop   => rfl

theorem cap_estop_zero : cap estop = 0 := rfl

/-- 主定理：经过急停仲裁后，限速恒为 0。 -/
theorem after_estop_cap_zero : ∀ m, cap (arb m estop) = 0 := fun
  | .manual  => rfl
  | .auto    => rfl
  | .degrade => rfl
  | .estop   => rfl

/-- 补充：estop 对 degrade 仍然双向压制；degrade 压制 auto/manual。
（此前误写"degrade 压制一切"，estop 情形反例被编译器当场拒绝——小核的胜利。） -/
theorem estop_over_degrade : arb degrade estop = estop := rfl

theorem degrade_over_auto : arb degrade auto = degrade := rfl

theorem degrade_over_manual : arb degrade manual = degrade := rfl

#print axioms after_estop_cap_zero
#print axioms estop_wins_left
#print axioms estop_wins_right
