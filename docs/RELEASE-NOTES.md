# 版本与契约变更说明

本文件是**契约变更的唯一登记处**。凡是动过 `schemas/`、线格式布局或档案语义的，
都必须在这里留一行，写清"是否向后兼容"和"为什么这么改而不是放宽约束"。

---

## 0.3.0 · 2026-12-25

**行为变更：μ 不确定度进入判据**（依据 `docs/GROUND-WHEEL-REPLAY.md` 的回放结论）

- `sensor_frame.v0.1` 新增可选字段 **`friction_sigma`**；轮式判据改为
  `μ_eff = μ_obs − k·σ`，`a_max ≤ μ_eff·g`。k 来自档案 `mu_confidence_k`（默认 2.0），
  σ 缺省时行为与 0.2.0 **逐位一致**（向后兼容，有回归锁）。
- 不确定度大到吃掉全部附着时**不拒裁决**，而是钳到保守下界（`mu_margin_floored=true`）——
  与 PHYS1 两段式同一立场：拒裁决等于雨天无安全网。
- 非法 σ（负数 / NaN / inf / 非数值）与负 k → **PHYS3 / PHYS4** 拒绝。
- verdict 新增可选回显 `friction_sigma` / `mu_effective` / `mu_confidence_k` /
  `mu_margin_floored`（additive，未进 required）。

**为什么这么改（不是加功能，是补漏）**

回放显示：0.2.0 的 `a ≤ μ·g` 钳制用的是**同一个被高估的 μ**，因此对乐观偏差毫无防御——
留出行危险侧 58.7%。σ 下界把同一工况的危险侧压到 **10.2%（k=3）**，
且过保守比例 10.8%，**优于在输出端乘平折扣**（同等危险侧需 27.7% 过保守）。
σ 不是拍的：由修正表残差按（表面条件 × 速度桶）标定，**只用标定线估计，留出线不参与**。

**仍未解决（写在这里，不被新版本号掩盖）**

- 系统性偏置仍占主导：k=3 后危险侧仍有 10.2%；下分位治散布不治偏置，
  剩余部分要靠真实 μ 标定与修正表迭代，加大 k 只会推高误急停。
- plant 仍是 3-DOF 仿真，"真值"非路测值；接真实车队数据后必须重跑同一套判定（含 σ 标定）。

## 0.2.0 · 2026-12-25

**行为变更（相对 0.1.0，务必读）**

- **快照时龄进物理量**：`reaction = v·(t_react + age)`。0.1.0 只把时龄当闸门（AGE1 拒/放），
  预算内的 149 ms 旧帧按零误差计——120 km/h 下即 5.0 m 未建模误差，系统性高估安全余量。
  同时新增 **AGE2**（时间戳超前＝时钟不同步 → 拒裁）；verdict 增
  `snapshot_age_ms` / `age_distance_m` / `reaction_time_used_s`。
- **档位归一**：`arbiter.TIER_A_FRAC`（decel=0.4 / evade=0.6 / stop=1.0）+ 指令字段
  `a_target_frac`。**潜艇 decel 从满倒车 100% 改为 40%**——同名档位必须同义。
- **PR #1 评审修正（合并前发现并修）**：
  · 3-DOF 模型原先只钳横向、纵向需求透传，`demanded |Fx| > μ·Fz` 时合力越过摩擦圆且无标记；
    改为两步钳制，`|F| ≤ μ·Fz` 恒成立并输出 `fx_saturated_*` / `fx_*_demanded_n`。
  · 观测门禁原先不查 `state` / `uncertainty`，"known + 零协方差"（谎报完全精确）可直通；
    现补 OBS1..OBS8 标签，拒未知/空/零/负协方差。

**新增能力**

- 塔吊防摇机理内核 `kernel/crane.py`（闭式摆周期 + ZV 输入整形，naive/shaped 双轨余量）。
- 铁路文献参数接入：`kernel/data/rail_line_params.json`（逐项出处）+ `--params` 重跑同一套判定。
- 卫生门禁：`tools/metrics_gate.py`（README 声称 == 实测）、`tools/version_consistency.py`
  （版本单源与三端一致）；ci_mirror 补行尾取证 / workflow 模板体检 / Schema 契约红线。
- 版本单源化：`make_wheel.py` / `make_sdist.py` 从 `kernel/__init__.py` 读版本
  （此前 4 处各写一份，必漏）。

**发布与选择建议**：PyPI `vehicle-ir==0.2.0`、GitHub Release `v0.2.0`、GHCR 同 commit。
0.1.0 不撤回（可能已有人安装），但**新集成请用 0.2.0**——0.1.0 的时龄语义偏乐观。

**安全声明（不变）**：`SIMULATION_ONLY`；无 ISO 26262 / SOTIF / ISO 21434 论证；
`rail` / `crane` 为 `FIXTURE_ONLY`，仅用于仿真契约验证与算法原型；
严禁用于实车制动、转向或硬件急停。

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
| **新增可选字段 `snapshot_age_ms` / `age_distance_m` / `reaction_time_used_s`**；**反应项改为 `v·(t_react + age)`；新增 AGE2（时间戳超前拒裁）** | `kernel/physics.py` + `schemas/physics_verdict.v0.1.schema.json` | verdict 字段 additive；**刹停/余量为行为变更（更保守）** | 此前时龄只当闸门（AGE1）：149 ms 旧帧在 120 km/h 下携带 5.0 m 距离误差却被按零误差计，系统性高估余量。**否决**只收紧默认预算：那是把误差藏小而不承认它。**采纳**折入反应项，旧帧余量必须变差；回归锁 `tests/test_frame_age.py`（拆项即挂：去掉 age 项 5 条失败、去掉 AGE2 守卫 1 条失败）。外部触发：厂商"时延→制动距离"口径换算（见 `docs/EXTERNAL-CALIBRATION.md`，来源为用户转述、未核实） |
| **档位归一 `TIER_A_FRAC`（decel=0.4/evade=0.6/stop=1.0）**；**指令新增可选字段 `a_target_frac`**；**潜艇 decel 从满倒车 100% 改为 40%** | `kernel/arbiter.py` + `schemas/actuation_command.v0.1.schema.json` + 场景 `submarine-watch` | 字段 additive；**marine decel 为行为变更** | 同名档位不同义：轮式 decel=40% 制动、潜艇=满倒车，跨底盘不可比（README 边界早已登记为"待设计决定"）。**采纳**档位以 a_target/a_max 分数定义、执行量按线性近似换算；非线性执行特性上真机前按 §HON2 实测重登。回归锁 `tests/test_decel_normalization.py`（拆项即挂：改回满倒车挂 2、去掉分数字段挂 4） |
| **0.3.0：输入新增可选 `friction_sigma`；轮式判据改 `μ_eff = μ_obs − k·σ`；verdict 增 4 个回显字段；新增 PHYS3/PHYS4** | `kernel/physics.py`、`kernel/adapters.py`、`schemas/sensor_frame.v0.1.schema.json`、`schemas/physics_verdict.v0.1.schema.json` | 字段 additive、**未进 required**；σ 缺省时逐位兼容 0.2.0；**给 σ 时为行为变更（更保守）** | 回放证明 PHYS1 的 `a ≤ μ·g` 用的是同一个被高估的 μ，防御不了乐观偏差（留出行危险侧 58.7%）。**否决**输出端平折扣（同等危险侧要多付 27.7% 过保守）。**采纳**下分位：危险侧降到 10.2%（k=3）且过保守仅 10.8%。回归锁 `tests/test_mu_margin.py` 10 项（把 σ 挪出判据即挂 3 项；含"distance 写在顶层会得到永远 ok"这一自测陷阱的教训注释） |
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

- **PyPI 已发布**：`vehicle-ir` 0.1.0（`pip install vehicle-ir`）。发布由 GitHub Actions
  `release.yml` 完成：版本一致性 → 发布前门（单测/18 向量/18 场景）→ 纯标准库构建
  wheel+sdist → `twine check` → 上传 → **从公网索引装回来跑 18 项自检**。
  独立复核（非 runner）：索引 JSON 列出两个产物；本机全新 venv `pip install vehicle-ir` 成功；
  装后 `vehicle-live --selftest` = 18/18。
- 发布排错记录（写给后人，别重踩）：
  1. `run#1` 红在版本一致性——干跑时 ref 是分支名却被当 tag 比对（设计缺陷，已修）；
  2. `run#3`/`run#4` 红在上传——**twine 6.x 只要检测到 Actions 的 OIDC 环境变量，
     就优先走可信发布并忽略显式提供的账号凭据**，报 `invalid-publisher`；
     修法是该步 `unset ACTIONS_ID_TOKEN_REQUEST_URL/ACTIONS_ID_TOKEN_REQUEST_TOKEN`
     强制 token 认证；
  3. `run#5` 仍红是因为**修复根本没推上去**：远端被其他会话推进导致非快进被拒，
     而我丢弃了 push 输出没察觉。教训：每次推送都要核对本地与远端 sha。
- 开发机本身发不出去：出口策略对 `upload.pypi.org` 的 POST 一律 405（与凭据无关，
  用无效凭据同样 405），所以上传必须由 runner 完成。
- PyPI 侧可信发布方（OIDC 路线）仍未登记——保留为回退，登记需一次人工密码确认。

- 铁路闭环是**机理验证**（Polach 形式文献模型 + 注入偏差），非线路实测；
  真实粘着/波速参数须按 `docs/INDUSTRY-SELECTION.md` §5 替换后**重跑同一套判定**。

- 铁路/塔吊档案的 `max_decel`、波速 `150 m/s` 属文献量级设定，**须核实后替换**
  （清单见 `docs/INDUSTRY-SELECTION.md` §5）。
- 摩托的侧翻（倾角）约束只在执行包络里表达，横向动力学未建模。
- 慢车道（LLM）侧只有纪律与契约，不含模型实现。
- 未发布到 PyPI：需要账号与 trusted publishing 决策，属用户侧动作。
