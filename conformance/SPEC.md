# VehicleIR Conformance Suite（V2）

**suite_version**: 1.0.0 · **cases**: `cases/v1/cases.json` · **runner**: `tools/conformance_runner.py`

## 目的（plan1《全账号科研工程体系实施方案》§2.5 V2）

多类输入契约**统一**且错误行为**明确**：把 V1 映射层（`kernel/observation_mapper.py`）
对"什么输入必须接受、什么输入必须以什么标签拒绝"的全部承诺，冻结成一份
版本化、可机器执行、零依赖的黄金用例集。任何对映射器的改动都必须先过本套件；
任何行为变化都要求同步修改 cases 并在 PR 里说明理由。

## 用例形态

```json
{
  "id": "unit-ambiguous-speed",
  "category": "unit",
  "description": "无单位后缀的歧义字段必须拒绝，不得按字段名猜单位",
  "observation": { ...observation-v0.3 载荷... },
  "call": { "chassis_type": "...", "now_ns": 0, "...": "map_observation 关键字参数" },
  "expect": {
    "verdict": "REJECTED",
    "code": "MAP5",
    "missing": ["speed"]
  }
}
```

- `verdict: REJECTED` → 断言 `MappingRejected.code` 精确相等；`missing`（可省）断言精确列表。
- `verdict: MAPPED` → 断言 `frame_subset` / `receipt_subset` 为实际输出的子集；
  `same_source_hash_as: <case-id>` 断言两用例的 `receipt.source_hash` 相同（追溯项）。

## 类别覆盖（方案 §2.4 测试矩阵，8 类全覆盖）

| 方案类别 | 本套件 category | 用例 |
|---|---|---|
| 单位 | `unit` | C14, C15 |
| 坐标 | `coordinate` | C11 |
| 时间 | `time` | C03, C04 |
| 缺失 | `missing` | C05, C06, C07, C17 |
| 异常 | `anomaly` | C08, C09, C10, C16 |
| 版本 | `version` | C01, C02 |
| 追溯 | `traceability` | C21 |
| 安全 | `safety` | C12, C13 |

另有 `mapped` 类（C18/C19/C20）锁定**正确路径**的输出形状：速度=矢量模、
`externally_supplied` 溯源、per-sensor 健康的忠实拆分（命名 diagnostics 语义为
"坏传感器集合"，radar 被列名 → radar_ok=false——以实测冻结，非直觉）。

## 判据来源

全部期望值来自对 `map_observation` 的**实测探针**（2026-12-31，HEAD `47404b04`），
不是凭文档推断。MAP 语义见 mapper 模块 docstring。

## 运行

```bash
python3 tools/conformance_runner.py --print-summary   # 退出码 0 = 全部符合
```

回执（JSON）含 `suite_version` / `cases_digest` / 每例结果 / `all_conforming`；
刻意**不含墙钟**，同一代码 + 同一用例集两次运行的回执逐字节相同（确定性由测试锁定）。

## 边界声明

- 本套件约束的是 **mapper 契约**，不覆盖 `kernel/adapters.py`（冻结适配器，
  其零填充/墙上时钟回退行为已知违反方案 §2.3，改动需走黄金往返向量门禁）。
- 零依赖：runner 只用标准库，受 conformance.yml 的 AST 零依赖门管辖。
