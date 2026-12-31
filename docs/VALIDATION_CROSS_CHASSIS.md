# VehicleIR 跨底盘验证报告

**版本**：v1.0 · **日期**：2026-12-31 · **代码基线**：`vehicle-universal-ir` 工作树 `b0e605dfd`（含 V1 映射层 #2 / V2 Conformance Suite #3 / V3 裁决链接入 #4 的变更内容；远端 main 对应 squash commit `af8d3bf9`）
**生成方式**：全部数字来自本机现场执行，非文档抄录。执行环境 Windows / Python 3.12。

---

## 一、验证基线（三项全通过）

| 验证 | 命令 | 结果 |
|---|---|---|
| Conformance Suite（V2） | `python tools/conformance_runner.py` | **21 例 / ALL CONFORMING**，缺失类别 0，`cases_digest = sha256:51e5e21efc0f` |
| 全量单元测试 | `python -m unittest discover -s tests` | **Ran 220 tests … OK** |
| 仓库自检门 | `python tools/ci_mirror.py` | **23/23 关卡通过** |

`cases_digest` 与本轮早先一次独立运行一致 —— 用例集内容未变，套件可复算。

## 二、底盘覆盖矩阵（接口 / 适配器 / 档案分列，不混为一谈）

| 底盘类型 | mapper 枚举 | 输入适配器 | 已配置档案 | 线格式 |
|---|---|---|---|---|
| ground_wheel | ✓ | ✓ `adapters.py` | car · truck · motorcycle | can-fd |
| rotorcraft | ✓ | ✓ `adapters.py` | drone | mavlink |
| fixed_wing | ✓ | ✓ `adapters_ext.py` | fixed_wing | mavlink |
| marine | ✓ | ✓ `adapters_ext.py` | submarine | can-fd |
| legged | ✓ | **✗ 无适配器** | **✗ 无档案** | — |

**结论口径**：映射层的底盘枚举是 5 类，**端到端可跑的是 4 类**；`legged` 目前只有枚举位置。任何"支持 5 种底盘"的表述都是把接口当实现。

## 三、端到端物理裁决（同输入两次调用的实测）

| 档案 | 输入 | severity | 停车距离 | 余量 | 线格式 | computed_by |
|---|---|---|---|---|---|---|
| car | 72 km/h · 目标 30 m · μ0.85 | collision_imminent | 34.57 m | **−4.57 m** | can-fd | deterministic_kernel |
| truck | 54 km/h · 60 m · μ0.70 | ok | 30.00 m | +30.00 m | none | deterministic_kernel |
| motorcycle | 60 km/h · 25 m · μ0.90 | collision_imminent | 27.32 m | **−2.32 m** | can-fd | deterministic_kernel |
| drone | 12 m/s · 40 m · 高 20 m | ok | 25.20 m | +14.80 m | none | deterministic_kernel |
| submarine | 4 m/s · 50 m · 深 60 m | ok | 19.20 m | +30.80 m | none | deterministic_kernel |

四类底盘共用同一条 `physics.compute_verdict` 内核，裁决均由确定性内核产生（`no_llm_in_fast_lane` 守卫在快车道恒为真）。

## 四、本轮新测出的缺陷：`verdict_id` 依赖墙上时钟

| 调用方式 | 300 次同输入调用产生的不同 `verdict_id` 数 |
|---|---|
| 不传 `timestamp_ms` | **11** |
| 显式传 `timestamp_ms` | **1** |

根因：`pipeline.to_frame()` 在原始读数缺 `timestamp_ms` 时执行 `raw.setdefault("timestamp_ms", int(time.time() * 1000))`，而 `verdict_id` 哈希整个 frame（含时间戳与由此派生的 `frame_id`）。代码注释把这称为"演示场景真实时间即新鲜度"，但它带来一个未声明的后果：**同输入的回执 ID 不稳定**，跨毫秒边界即改变。第三节的 car 行就是这样被现场抓到的（其余四个档案是**恰好**落在同一毫秒内才显得稳定——不是安全）。

建议（未改动，属数值/契约变更需走本仓黄金向量门）：
1. 把显式 `timestamp_ms` 设为回执可复算的**前置要求**（缺失即拒绝，与 V1 映射层 MAP6 的处理一致）；或
2. 保留墙上时钟打点，但 `verdict_id` 只哈希物理量、把时龄字段单列到 provenance。

## 五、已知且仍在的缺陷（V1 记录，本报告不掩盖）

已冻结适配器 `kernel/adapters.py` 存在三处违反映射层纪律的写法：

```python
"accel_mps2": float(raw.get("accel_mps2") or 0.0)                  # 缺失填零
"timestamp_ms": int(raw.get("timestamp_ms") or time.time() * 1000) # 陈旧帧打当下时间戳，可绕过 age_budget_ms
vision_ok = bool(raw.get("vision_ok", True))                        # 未知即默认健康
```

V1 映射层（`kernel/observation_mapper.py`）**不复现**这三条，并对每个不可推导字段给出具名拒绝（MAP1–MAP9）；但**适配器路径仍然带着它们**。二者共存是本仓当前事实状态，修改冻结适配器需黄金往返向量门禁，属独立 PR。

## 六、不可逾越的边界（原文照录，非本报告新增限定）

- 全部档案 **`sim_only = true`**：本仓从未在真实硬件上运行过该内核，未做实车闭环
- CAN 基础 ID（`0x18FA0000` / `0x18FB0000`）为**本仓自定义**，未登记 DBC，量产前须替换为主机厂分配值
- MAVLink 消息号 **8100 为自研**，未在官方消息集注册
- 管道不做滤波、融合与定位；输入必须是已归一的实时读数
- 因此：本报告证明的是**表示与物理裁决链在四类底盘上可复算、契约可执行**，不证明任何实车安全性

## 七、本次未覆盖 / 待办

| 项 | 状态 |
|---|---|
| `legged` 底盘适配器与档案 | 未实现（仅枚举） |
| 真实 CAN / 台架回放 | 未做（本仓仅只读影子模式，`sim_only=true`） |
| 冻结适配器三处零填充/墙上时钟回退 | 未改（需黄金向量门） |
| Conformance Suite 对 `legged`/MIC 旋转适配的覆盖 | 无（v0.1 未实现旋转适配，MAP6 显式拒绝） |
