# 版本与契约变更说明

本文件是**契约变更的唯一登记处**。凡是动过 `schemas/`、线格式布局或档案语义的，
都必须在这里留一行，写清"是否向后兼容"和"为什么这么改而不是放宽约束"。

---

## 0.1.0 · 2026-12-25

### 新增能力

| 项 | 位置 | 说明 |
|---|---|---|
| 实时输入演示管道 | `kernel/pipeline.py`、`kernel/cli.py` | 原始读数 → SensorFrame → 裁决 → 指令 → 线格式 → 逐字节往返 → 人话解释。单条约 60 µs，零模型调用、零网络 |
| 档案单一注册表 | `kernel/profiles.py` | car/truck/drone/motorcycle/fixed_wing/submarine 收拢到一处（此前同一组数字在 demo 与 tests 各抄一遍） |
| 线格式执行量打包 | `kernel/adapters_out.py` | `pack_brake/unpack_brake`（轮式 3 字节）、`pack_thrust/unpack_thrust`（潜艇 4 字节）；解包侧对长度不符与超包络一律拒绝 |
| 生效动作单一来源 | `kernel/arbiter.effective_action()` | stop→evade 升级判定只此一处，管道读取它，不再复制规则 |
| 往返向量 16 → 24 | `conformance/roundtrip_vectors.json` | 新增潜艇 CAN-FD 4 条、固定翼 MAVLink 4 条；由 `tools/gen_roundtrip_vectors.py` 生成，**不手写 hex** |
| 铁路机理闭环 | `kernel/rail.py`、`training/train_rail_mu.py` | Polach 形式粘着 + 制动波延迟；蒸馏 μ 修正表经现有桥消费。**机理验证，非线路实测** |
| 可安装包 | `pyproject.toml`、`tools/make_wheel.py` | 顶层导入名 `vehicleir`（避免 `kernel` 这类通用名），console script `vehicle-live`，零运行时依赖 |
| 交付镜像 | `Dockerfile` | 两阶段：标准库造 wheel → `pip --no-index` 安装；`ENTRYPOINT vehicle-live`，默认跑 `--selftest` |

### 契约变更登记

| 变更 | 对象 | 兼容性 | 理由与被否决的替代方案 |
|---|---|---|---|
| **新增可选字段 `depth_m`** | `schemas/sensor_frame.v0.1.schema.json` | **向后兼容（additive）** | 旧实现把潜艇深度写成 `altitude_m` 的负值，而 schema 规定 `altitude_m minimum: 0` → marine 帧从来没通过校验。**否决**放宽 `altitude_m ≥ 0`：那会同时削弱航空侧的高度保证。**采纳**独立字段 + `ADP3` 拒绝两者同时给出 |
| `frame_id` 确定性化 | `kernel/pipeline.py`（仅管道层，适配器不变） | 行为变更（收敛） | `verdict_id` 哈希整个 frame，而适配器用 `time.time()` 生成 `frame_id` → 同输入两次跑出不同 ID，回执无法复算。显式提供 `timestamp_ms` 时改用确定性 ID |
| 线格式字段布局 | `pack_brake` / `pack_thrust` | 新增，未登记 DBC | CAN ID（`0x18FA0001` / `0x18FB0002`）与 MAVLink msgid 8100 均为本仓自定义，**量产前必须登记 DBC / 注册官方消息集**（见 README 边界） |

### 数据与声称纪律（本版本起写进工件）

- 铁路蒸馏表工件 `training/artifacts/rail_mu_table.json` 的 `data` 字段自带
  **`FIXTURE_ONLY — 非线路实测`**，并有测试钉住该声明存在
  （`tests/test_rail_loop.py::test_fixture_only_labelled`）。
- 闭环结论只在"机理"层：留出线路上 MAE 24.16 m → 7.45 m、危险侧 32.1% → 10.7%，
  且**两条对照各管一件事**（打乱桶对应 C<D、修正方向取反 C<E 且 E>A）。
- 第一版对照写成"打乱后不得优于基线"，实测无效（所有桶残差同号，随便打乱都仍在向下修正）。
  已改为上述两条，并把失败原因写在训练脚本注释里——**对照失效也是结论**。
- 全仓档案仍强制 `sim_only=true`；`tests/test_pipeline.py` 逐项断言，防止有人偷偷上真车声称。

### 已知未做（不藏着）

- **未发布到 PyPI**：名字 `vehicle-ir` 已核查为空闲；开发机出口策略对
  `upload.pypi.org/legacy/` 的 POST 一律返回 405（用一个明显无效的凭据探测也是 405，
  证明是方法级拦截而非鉴权失败），因此无法从本机发布，也无法在本机验证 token 有效性。
  发布通路已备好（`.github/workflows/release.yml`，OIDC 可信发布 + 发布后从公网索引装回冒烟），
  待用户在 PyPI 侧登记可信发布方后由 tag 触发。
- 铁路闭环是**机理验证**（Polach 形式文献模型 + 注入偏差），非线路实测；
  真实粘着/波速参数须按 `docs/INDUSTRY-SELECTION.md` §5 替换后**重跑同一套判定**。

- 铁路/塔吊档案的 `max_decel`、波速 `150 m/s` 属文献量级设定，**须核实后替换**
  （清单见 `docs/INDUSTRY-SELECTION.md` §5）。
- 摩托的侧翻（倾角）约束只在执行包络里表达，横向动力学未建模。
- 慢车道（LLM）侧只有纪律与契约，不含模型实现。
- 未发布到 PyPI：需要账号与 trusted publishing 决策，属用户侧动作。
