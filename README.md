# vehicle-universal-ir — 通用载具中间表示与快慢双车道执行框架（v0.1）

> 🏠 [账户主页](https://github.com/YIMENGLAOSHI) ｜ 🗂 [全目录 garden-index](https://github.com/YIMENGLAOSHI/garden-index) ｜ 📜 [运营登记 garden-registry](https://github.com/YIMENGLAOSHI/garden-registry)

一句话：**「前方有障碍物，不管什么交通工具都得停下」是物理裁决层的事；
「汽车动轮子、飞机动螺旋桨」是输出适配器的事；「大模型怎么说」是慢车道的事，
永远不进控制链。** 三件事解耦，本仓把它们钉进契约、黄金向量与仲裁纪律。

版本与验证：**v0.1 契约层已闭环 —— 208 项测试、23 道自检门（每道都带"必须拦下一次"的负向对照），
五类底盘（轮式/两轮/货车/旋翼/固定翼）走同一套中间表示与裁决接口，单次快车道裁决 0.015–0.066 ms，
输出逐字节可重放**。集成与交付状态见文末「边界」。

## 一分钟看到效果：实时数据进 → 裁决出（投资人/评审入口）

不用读代码，把你手上那类交通工具的实时读数丢进去，立刻得到判定、指令和一段人话解释：

```bash
# 单条：轿车 72 km/h，前方 30 m 静止障碍，路面 μ=0.85
python tools/live_demo.py --json '{"profile":"car","raw":{"speed_kmh":72,"distance_m":30,"friction_mu":0.85}}'

# 自带样例（8 条，含 2 条应当被拒的）：轮/雨/货车/旋翼/固定翼/潜艇 + 过龄快照 + 未知底盘
python tools/live_demo.py --input conformance/sample_telemetry.jsonl

# 流式：设备吐多少接多少（每行一条 JSON），Ctrl-C 结束
python tools/live_demo.py --input -

# 逼近演示：目标从 120 m 连续逼近到 0，看严重度在什么物理量处抬升
python tools/live_demo.py --feed 6 --hz 10

# 自检：五类底盘端到端 + 6 条必须被拒的负向对照（CI 同款）
python tools/live_demo.py --selftest
```

真实输出（本机跑出来的，非示意）：

```
[car · ground_wheel] COLLISION_IMMINENT
      车速 20.0 m/s（72 km/h），路面附着系数 μ=0.85。要停住需要 34.6 m（含反应 6.0 m），
      而目标只在 30.0 m 处 → 余量 -4.6 m → 判定 collision_imminent：按当前物理量已停不住，立即全力制动。
      生效动作 stop ｜ 指令 {"brake_pct": 100} ｜ 线格式 can-fd ｜ 往返校验 True
      裁决 urn:vehicle-ir:verdict:... ｜ no_llm=True ｜ 纪律 白名单+包络+车道+出处 全过
```

同一条命令换参数就能看见**跨底盘差异**，这正是立项主张的证据：

| 输入 | 刹停距离 | 判定 | 下发执行量 |
|---|---|---|---|
| 轿车 72km/h μ=0.85 | 34.6 m | collision_imminent | `brake_pct=100` |
| 同车 μ=0.30（雨天） | 74.0 m | watch（a 钳到 μ·g=2.94，**不拒裁**） | `brake_pct=40.0` |
| 12t 货车 90km/h | 75.0 m | critical | `brake_pct=100` |
| 四旋翼 12m/s | 25.2 m | collision_imminent | `pitch_deg=-25, climb_rate_mps=5` |
| 固定翼 55m/s（空中） | **1041.3 m** | collision_imminent（飞机不能"急停"） | `throttle_pct=0, climb_rate_mps=8` |
| 潜艇 5m/s 深度 60m | 29.0 m | watch | `reverse_thrust_pct=100` |

三点投资叙事在这条管道上是可验证的，不是 PPT：

1. **一套内核服务多类载具**：同一份 `physics.py`，换档案与适配器即换底盘，
   固定翼算出 1041 m 而不是假装能刹停——**通用性没有以牺牲真实性为代价**。
2. **大模型不进控制链**：每条输出都带 `no_llm=True` 与确定性内核出处，
   仲裁器对慢车道强制执行 `payload` 必须为空（SLOW1，负向对照已拦）。
3. **延迟可量化**：单条裁决为微秒级纯算术，无网络、无 token 消耗。

## 架构（与 score-universal-ir 同构的解耦）

```
各底盘原始传感器（轮速/旋翼转速/IMU/测距/μ估计…）
        │  输入适配器（按底盘，冻结契约）            ← 解耦点①
        ▼
归一 SensorFrame（速度/加速度/障碍距离/闭速/摩擦μ/坡度/传感器健康）
        ▼
确定性物理裁决内核（快车道，纯算术，无 LLM 无 token，实测 <1ms）
   停车距离 = v²/(2·a_max) + v·(t_react + 快照时龄) ；余量 = 距离 − 停车距离
   时龄不是"新鲜与否"的是非题：120 km/h 下 150 ms 旧帧就是 5.0 m，必须进物理量
   a_max 取自该底盘**实测**档案（轮式还受 μ·g 物理上限约束）
        ▼
PhysicsVerdict（通用：severity / required_action_class，与底盘种类无关）
        ▼
仲裁器（唯一出口）：白名单 / 包络 / 车道纪律 / 出处纪律        ← 解耦点②
        ├─ 快车道 fast_override ─► 输出适配器（按底盘）─► 轮：brake_pct,steer_deg
        │                                                桨：pitch_deg,climb_rate_mps
        └─ 慢车道 slow_advice ─► 模板化建议文本（payload 必为空）  ← 解耦点③
```

## 三层解耦的实现位置

| 用户需求 | 本仓实现 | 门禁 |
|---|---|---|
| 物理因素→滑行/碰撞，按自身体积质量等属性计算，与底盘无关 | `kernel/physics.py`：同一公式、参数取自各底盘实测档案 | 同一障碍×三底盘裁决同构（tests） |
| 数据源按交通工具分类讨论，不能直接套同一公式 | `kernel/adapters.py` 输入适配器：轮式必带 μ（PHYS2 拒缺），旋翼 μ=null；a_max 是各底盘实测值，内核不越界通用化 | 非物理减速被拒（PHYS1） |
| 输出按底盘分类（轮 vs 桨，不可混为一谈） | 仲裁按 `profile.actuators.fields` 白名单+包络生成指令 | 越包络拒（ENV1）、越权字段拒（ARB2） |
| 指挥层与工具层解耦（agent 工作流） | 裁决/仲裁/适配器三层各管一段；慢车道（LLM）只能产出 slow_advice | 慢车道带执行字段必拒（SLOW1） |
| 快系统无延迟（对齐特斯拉式系统）、慢系统可延迟 | 快车道纯算术实测 **0.015–0.066 ms**（预算 50ms 的千分之一量级）；慢车道文本可延迟生成 | 快车道出处必须为确定性内核（ARB1/HON1） |

## 运行

```bash
python tools/ci_mirror.py                      # 一条命令跑完 CI 门禁（23 项检查；卫生 5 门在 CI 中合为两步）
python tools/vehicle_check.py selftest        # 18/18 黄金向量（8 正 10 负）
python tools/live_demo.py --selftest          # 23/23 项自检（22 条场景含 7 条负向对照 + 1 项复算确定性）
python -m unittest discover -s tests -p "test_*.py"   # 208 项：内核/仲裁/线格式/管道/语义反哺/时龄/档位/塔吊/铁路/动力学/观测门禁/OOD漂移/μ下界/反馈闭环/观测映射层
python tools/metrics_gate.py                  # README 声称数字 == 实测数字（防文档漂移）
python demo_fastslow.py                       # 立项场景端到端演示
python tools/gen_roundtrip_vectors.py         # 重新生成 24 条线格式往返向量（轮8/桨8/潜4/固4）
python training/train_rail_mu.py              # 铁路 μ 闭环重训（A/B/C + 两条对照）
python training/train_rail_mu.py --check      # 已提交工件与指标可复算
python tools/make_wheel.py && python tools/make_wheel.py --check   # 打包与构建一致性
```

## 黄金向量覆盖的越界注入（每条负例断言规则标签）

裁决被 LLM 生成（HON1）、档案冒充实车（HON2）、慢车道夹带刹车（SLOW1×2）、
快车道无裁决出处（ARB1）、未知底盘/负速度/μ 超物理范围（BASE）、
缺 speed 字段（BASE）、未知字段（BASE）。

## 测试覆盖的关键行为

- **确定性**：同输入裁决逐字段一致（含哈希 ID）
- **快车道延迟**：1000 次均值 <1ms（硬断言）
- **同一障碍三种底盘**：裁决数值随质量/制动/反应时间变化（卡车 75m > 轿车 52.1m > 旋翼 106.7m，
  余量 +7.9 / −15.0 / −46.7 m），字段结构同构
- **同一类别不同指令**：轮式 `brake_pct`，旋翼 `pitch_deg+climb_rate_mps`
- **旋翼刹不住时**：仲裁显式升级 evade（爬升 5m/s + 俯仰 −25°），不是内核的猜测
- **仲裁四拒**：慢车道夹带执行、包络越界、出处非内核、底盘不一致
- **内核三拒**：快照过龄（120km/h 下 100ms 偏差即 3.3m——技术方案 §2.5 的机器化）、
  非物理减速（a_max > μ·g）、档案与快照底盘不一致

## 语义模型反哺纯算术内核（training/ → kernel/semantic_bridge.py）

架构与红线：训练（scikit-learn，`training/` 目录单列依赖，引擎仍零依赖）只发生在离线；
**部署工件是一张蒸馏修正表（JSON，16 桶，带 self_sha256 完整性自证）**，引擎侧
`kernel/semantic_bridge.py` 纯 stdlib 消费。反哺的四条硬规则：

1. 语义层只修正**参数估计**（μ），永不产生指令、永不改裁决规则——技术方案 §1.1
  「无语言模型进主回路」的机器化：LLM/大模型连修正都不进，只有蒸馏后的查表；
2. 修正幅度硬钳制 **±0.25**；
3. PHYS1 不可逾越：修正后 a_max 仍受 μ·g 上限（与内核同一条物理律）；
4. 工件哈希篡改 → 拒用修正、回退原始 μ 并标记（负向测试在案）。

为什么需要它：车载 μ 估计器在 wet/snow/muddy regime 有**系统性偏高偏差**
（合成数据实测 +0.12/+0.10/+0.08，危险方向）。训练结果：留出集 MAE
**0.0331 vs 观测基线 0.0867（改善 +0.0536）**；蒸馏表对模型最大偏差 0.1682（如实记录）。

**演示暴露并修复了内核一个真架构缺陷**：旧 PHYS1 把 μ·g < 档案减速能力一律
**拒绝裁决**——湿地天天如此，拒绝等于雨天没有安全网。改为两段语义：
(a) 档案 > 1.4g = 规格错误，拒；(b) 湿地钳制 effective a_max = μ·g，**继续裁决**。
修正后演示：重卡湿地 μ 0.62→0.489、停车 75.0→77.6m、余量 −20.0→−22.6（更诚实的悲观），
指令保持 brake 100%。

```bash
python training/train_semantic.py     # 训练+蒸馏（需 sklearn，仅离线）
python demo_semantic.py               # 修正前后裁决对照（纯 stdlib）
```

> **已发布到 PyPI**：`pip install vehicle-ir`（当前 0.1.0）。
> 发布由 GitHub Actions 完成，并在同一次运行里从公网索引装回来跑完 18 项自检；
> 发布链路两种模式并存——仓库配了 `PYPI_TOKEN` 走 API token，否则回退 OIDC 可信发布。

## 安装与封装

```bash
pip install vehicle-ir            # 已发布（0.1.0）
```

零运行时依赖（内核是纯算术）。已发布到 PyPI，也可从仓库产物离线安装。

```bash
# A) 用随包的标准库构建器（离线/内网可用，不需要 PyPI 或 setuptools）
python tools/make_wheel.py                     # → dist/vehicle_ir-0.1.0-py3-none-any.whl
pip install --no-index --no-deps dist/vehicle_ir-0.1.0-py3-none-any.whl

# B) 常规构建
pip install .
```

装好后导入名是 `vehicleir`（不叫 `kernel`——太通用、易与他人冲突）：

```python
>>> import vehicleir, json
>>> vehicleir.__version__
'0.1.0'
>>> r = vehicleir.decide('fixed_wing', {"speed_mps": 55, "distance_m": 900,
...                                     "closing_speed_mps": 30, "airborne": True})
>>> r['verdict']['severity'], r['command']['payload']
('collision_imminent', {'throttle_pct': 0, 'climb_rate_mps': 8})
>>> print(r['wire']['frame_hex'])          # 线上字节，已逐字节往返校验
```

命令行入口 `vehicle-live`（与仓库内 `python tools/live_demo.py` 是同一个 `main()`）：

```bash
vehicle-live --version
vehicle-live --selftest                       # 场景随包分发，装到哪都能跑
vehicle-live --json '{"profile":"truck","raw":{"speed_kmh":90,"distance_m":80,"friction_mu":0.7}}'
```

容器交付（两阶段构建：先造 wheel 再 `--no-index` 安装，内网可构建）：

```bash
docker build -t vehicle-ir:0.1.0 .
docker run --rm vehicle-ir:0.1.0 --selftest
echo '{"profile":"car","raw":{"speed_kmh":72,"distance_m":30,"friction_mu":0.85}}' \
  | docker run --rm -i vehicle-ir:0.1.0 --input -```

CI 里的「打包与安装冒烟」步骤会真实安装到临时目录并**切到仓库外**执行，
防的就是"仓库里能跑、装上就崩"。契约变更登记见
[`docs/RELEASE-NOTES.md`](docs/RELEASE-NOTES.md)。

## 首个行业闭环：铁路重载（机理层已通，线路数据待接）

`kernel/rail.py` 用 Polach 形式粘着模型 + 制动波传播延迟搭出铁路形态；
`training/train_rail_mu.py` 走"观测 μ 偏乐观 → 分桶蒸馏修正 → 桥侧 ±0.25 钳制 +
`a ≤ μ·g` 兜底"的闭环。**留出集按整条线路切分**（12 条留 4 条）：

| 方案 | 刹停距离 MAE | 危险侧误差（低估 >5%） |
|---|---|---|
| A 不修正 | 24.16 m | 32.1% |
| B 全局单因子线性修正 | 12.59 m | 31.8% |
| **C 分桶蒸馏表** | **7.45 m** | **10.7%** |
| D 打乱桶对应（对照） | 10.12 m | 16.6% |
| E 修正方向取反（对照） | 24.81 m | 32.1% |

C 同时优于 A 与 B；打乱对应关系变差（分桶有价值）；方向取反比不修还差（方向可信）。
**但这仍是文献形式仿真器上的机理验证（工件自带 `FIXTURE_ONLY` 声明），
不是线路实测**——真实的粘着/波速参数须按 `docs/INDUSTRY-SELECTION.md` §5 替换后重跑。

## 第二个行业闭环：塔吊防摇（机理层，ZV 输入整形）

`kernel/crane.py`——教科书闭式物理，零训练环（没有任何"从数据学来"的东西）：

```
摆周期    T = 2π·√(L/g)
稳态摆角  θ_ss = arctan(a_t/g)          小车恒定加速度下载荷的平衡角
ZV 整形   一步加速度 → 两个半幅脉冲，相隔半个摆周期
          模型准时残摆严格为零；频率误差 δ 下残摆分量 V(δ) = |cos(πδ/2)|
判据      余量 = 边界距离 − L·sin(θ)；档位同 TIER_A_FRAC
```

同一工况双轨出裁决：`margin_naive_m`（不整形）与 `margin_shaped_m`（ZV）并排——
`gained_m` 就是这套架构在该工况买回的米数。示例（L=30 m、a=0.5 m/s²、边界 1.2 m）：
naive 余量 **-0.33 m（越界，collision_imminent）**，ZV 整形余量 **1.20 m（ok）**；
模型频率偏 10% 时残摆分量 15.6%，余量仍有 0.96 m。

诚实边界同 `rail.py` 的 `FIXTURE_ONLY` 纪律（测试钉住该声明）：
忽略绳阻尼（残摆估计偏保守）、不建模吊钩群双摆/风扰/结构柔度（上真机前必须补）。

## 与两份立项文档的关系

行业落点见 [`docs/INDUSTRY-SELECTION.md`](docs/INDUSTRY-SELECTION.md)：两阶段法（先可行性门槛 `D≥3 且 H≥4`，再加权排序），候选池为铁路重载 / 塔吊防摇 /
盾构沉降 / 水下 DP。**第一站 = 铁路重载（粘着利用 + 制动波传播，加权 24.4）**；
盾构加权 21.6 但卡在数据门槛，ROV 卡在物理可辩护门槛——门槛先于分数说话。
其中列出的"需核实"事项未填数值，凭印象填比不填更糟。

智能驾驶项目群（本仓 + cave-slam-bench / caveofdr-sim / minilidar-supply-audit 等）的
分工、目标架构、90 天路线与 E01–E08 实验集，见
[`docs/INTELLIGENT-DRIVING-ROADMAP.md`](docs/INTELLIGENT-DRIVING-ROADMAP.md)；
平面 3-DOF 单轨动力学基线的方程、适用范围与验证要求见
[`docs/VEHICLE-DYNAMICS-V0.3.md`](docs/VEHICLE-DYNAMICS-V0.3.md)
（`kernel/vehicle_dynamics.py` + `kernel/observation_gate.py` 均为 SIMULATION_ONLY 研究基线）。

- 《车载多模态感知快系统技术方案》：本仓实现其 §1.1「无语言模型进主回路」、
  §4.5「建议模板化」、§6.1「仲裁唯一出口」的**软件纪律层**；
  传感器配置（7 可见光+3 红外+5 4D 雷达）、双 Thor 算力、PPS+PTP 对时等硬件域内容
  属于该文档，不在本仓假装。
- 《基于 YIMENGLAOSHI 资产的交通工具操作系统》：本仓即其**路线 B（VehicleIR + Adapter Bus）**
  的第一步（30 天里程碑里的「冻结 v0.1 Schema + 16 条黄金向量」已完成至 18 条），
  并延续其 §6 全部红线——特别是「非确定性组件绝不直接输出控制帧」与
  「未实测模块必须显式标注」。

## 边界（不声称）

> 本节是本项目**唯一**的交付状态声明处（原先在开头重复了一次，已移到这里）。
> 需要引用状态口径的，请引本节，不要引首页标语。

- 不声称任何功能安全能力：无 ISO 26262 / SOTIF / ISO 21434 论证，`sim_only` 是 v0.1 的
  强制字段，一切档案与裁决都只存在于仿真语境。
- 内核物理是**一维恒定减速模型**（v²/2a + 反应距离），不含轮胎载荷转移、ABS/EBD 动态、
  空气阻力与旋翼非定常气动力——a_max 的"实测值"在 fixture 里是设定的，不是实测的。
- 仲裁器是软件纪律镜像；真车规仲裁（ASIL-D MCU、心跳 1ms、切换 <10ms、防误切）
  属于硬件域，本仓不假装具备。
- 大模型在慢车道的具体实现（哪个模型、提示词、延迟预算）不在本仓——本仓只约束它
  **能说什么、不能碰什么**。
- ~~**decel 一档的绝对强度各底盘不一致**~~ → **v0.2 已修（2026-12-25）**：档位统一按
  `a_target/a_max` 分数定义（`arbiter.TIER_A_FRAC`：decel=0.4 / evade=0.6 / stop=1.0），
  指令带 `a_target_frac` 字段，制动执行量 = 分数 × 包络上限。行为变更：潜艇 decel 从
  满倒车（100%）改为 40%。分数→执行量按线性近似换算，非线性执行特性上真机前按
  §HON2 实测重登；回归锁 `tests/test_decel_normalization.py`（拆项即挂：改回满倒车挂 2、
  去掉分数字段挂 4）。
- 线格式执行量按包络**截断**而非报错（`pack_*` 系列）：内核已裁决过，线层不再改判；
  但解包侧对长度不符、uint8 超包络一律拒绝（THR1/THR2/BRK1/BRK2/BRK3），不静默补零。
- schema 变更纪律：本轮给 `sensor_frame.v0.1` **新增可选字段 `depth_m`**（additive，
  既有合法实例仍合法）。原因是旧实现把潜艇深度以负值塞进 `altitude_m`，
  与 schema 的 `altitude_m minimum: 0` 冲突——该违规由新增的管道 schema 校验抓出并已修正。
  放宽既有约束（如允许 altitude_m 为负）不被采用：那会同时削弱航空侧的保证。

## 立场：模型不进控制链（含一条现实反例）

**纪律**：大模型可以读、可以建议、可以解释，但**不直接写执行量**——这是
SLOW1（慢车道 payload 必须为空）与 ARB1（快车道指令必须挂确定性内核出处）的字面含义。
本仓从第一天就把它钉进契约与黄金向量，而不是写在 PPT 里。

**现实反例**（据用户 2026-12-25 转述，**未核实**）：某 OEM 的新版本在城市辅助驾驶中，
人驾状态下松开加速踏板，由 VLA 模型结合实时路况自行调整减速幅度。这是"模型直接写
执行量"的产品化——我们不判定它对错，只指出它缺少一样东西：**可审计的边界**。
模型给出的那个减速值，经过谁的钳制、依据哪个物理判据、出错时回溯到哪一行——
目前的公开口径里没有这条链。

**这不是立场冲突，是分工**：恰恰是这类功能，需要一个能讲清
"模型建议 → 钳到包络 → 挂上裁决出处"的层。本仓的语义反哺机制已经演示了这个形态
——模型只产出**参数修正表**（±0.25 钳制、PHYS1 不可逾越、哈希篡改拒用），
执行量永远由内核算出。若模型驱动执行量成为行业常态，这条纪律就从"保守"
变成"差异点"：逐字节回执 + 内核出处，正是事后审计唯一能用的东西。

**同一条新闻里的另一面**：该厂商把宣传口径换成了起步响应/变道时机/路线跟随这类
可体验指标——与地平线把 TOPS 换成时延同向。行业开始用"可量化、可复核的量"说话，
与本仓"只报快车道单次裁决 0.015–0.066 ms + 逐字节回执"的口径一致。
