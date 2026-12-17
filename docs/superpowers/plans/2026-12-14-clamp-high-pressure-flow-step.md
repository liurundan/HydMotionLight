# 105 高压锁模流量阶跃抑振（方案 C）实施计划

> **2026-12-15 修订**　下文保留 12 月 14 日首版的实施记录和试验参数。通用实现以[现行规格 §5](../../2026-12-14-clamp-high-pressure-flow-step-spec.md)和[复核结果](2026-12-14-clamp-high-pressure-flow-step-results.md)为准。首次范围、Task 3 的 105 几何比对、固定 rpm/s 以及 Task 4 的正补流和撤销逻辑均已取消。按轴配置参数 48，默认关闭，交接只保留负差跟踪。Task 5 增加了持续欠压提示。禁止根据历史清单恢复机型门槛或添加点动标志。

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 消除高压锁模段内流量上限上调引发的反复大幅削流、恢复及压力振荡，保留必要制动、达压效率和保压性能。

**Architecture:** 工艺层继续负责长按、短按与档位选择。C 库按同一压力命令中已经发生的上限变化工作，依次验证允许流量受控上升、推进交接跟踪和受限恢复。新增状态随每轴压力控制器清除，保留原有压力预测、限幅及保护顺序。

**Tech Stack:** C99、HydroMotionLib、CMake `unixgcc`、CTest、Python 3 与仓库已有 NumPy 曲肘模型。手工验收用 1 ms 同步录波。

**Spec:** [2026-12-14 高压锁模流量阶跃与压力振荡控制规格](../../2026-12-14-clamp-high-pressure-flow-step-spec.md) §2～§6，依据 2026-12-14 现场补充修正 §5.4 的来源识别要求。阅读计划和规格时以本节的修订为准。

## Global Constraints

- **不新增点动标志。** 液压库不识别点动来源，不读取 HMI 按键时长，不推断长按、短按。禁止新增对应的 PLC 引脚、轴参数、命令枚举、模式位或隐藏标记。`11/33`、`1/3` 只用于 CSV 分类。`FB_HydAxis`、PLCopen XML、IEC 数据布局和原有参数编号保持不变。
- **相同可见输入产生相同响应。** 规格 §5.4 中“只对已识别的点动调用生效”由此替换为“只对符合条件的高压段内提档生效”。自动 C 由 15 bar / 20% 同拍进入 120 bar / 40%，不触发。若自动工艺在同一高压目标下也提档，则同样适用方案 C。不能同时承诺同输入异行为。
- 本期只处理高压锁模。位置段点动、减速与防后溜、低压模保、阀时序、其他机型和直压轴不在本次优化范围。保留 30% 阶段和所有上限，不把 40% 硬编码为运行目标。
- 1 ms 控制周期。现场参数 `PIDType=2`、`Ksys=3.8`、`Kq=2.0`、`Kp=0.6`、`Ki=4.0`、积分限幅 0.5 L/min、46 Hz 陷波、参数 44 为 60 bar、45 为 0.5 mm/s、纹波阶次 0、卸压上限 300 rpm。参数 38 为 0 时使用原默认值，参数 35 的 20 ms 不替换压力参考的 12 拍延迟。
- 不提高工艺上限，不降低保护优先级。上限下调当拍生效，目标下降、Stop、急停、故障、卸压、轴失能和命令抢占先于平滑逻辑。保持 `P=0` 目标卸压与压力 Stop 撤销泵请求的差别。 [PressureHandle 的 EN 或 EXECUTE 下降](../../../src/motion_interface.c#L2746)只清调用实例，不能等同于撤销底层直接命令。工艺松键须在录波中核对实际 Stop、目标变化或其他轴端可见转换，库不监听按钮。
- 使用已有参数、函数和静态存储。每轴独立，禁止全局共享过渡状态、堆分配及实时路径文件操作。保持 16 轴，总池不超过 64,512 B。`src/motion_control.c` 保持 CRLF。不得把现场 CSV、`.omx/` 或 `out/` 混入功能提交。
- 本文件是执行清单。所有未勾选项均为后续工作，示例参数只用于离线筛选。每个功能任务先观察预期失败，再做最小改动并回归。每一项单独审阅差异后再提交，不推送或部署。

---

## 1. 基线、范围及验证原则

**工作基线**为 `aa67060`。原始记录位于 [docs/data_deg/1214](../../data_deg/1214/)。A 代表 160607，B 代表 160656，C 代表 143101 自动对照。术语“方案 C”与“记录 C”分开使用。

| 记录 | 120 bar 首拍 k | 提档 t | 第一次退出满流量 | 反复下降 / 恢复 | t100 | 超调 | 末 500 ms 纹波 |
|---|---:|---:|---:|---:|---:|---:|---:|
| A | 11260 | +331 ms | +343 ms | 3 对 | 953 ms | 1.250 bar | 1.751 bar |
| B | 13120 | +229 ms | +241 ms | 7 对 | 974 ms | 1.085 bar | 1.454 bar |
| C | 2230 | 高压入口即 40% | 无早期反复削流 | 0 对 | 818 ms | 1.245 bar | 1.456 bar |

原始压力驱动 C 回放只解释旧算法如何产生泵请求。对新算法的反事实判断必须用闭环对象。自动 C 反算的名义对象在两种提档时点均未复现原始多次振荡，需同时保留负载 +8% 和真实 A/B 作为不同证据。

**计划阶段复算的模型反例。** 复用 [PushController、TogglePlant 和 toggle_robust](../../../scripts/pressure_loop_sim.py#L1014)，按规格 §4.3 动态提档方法跑旧算法 2 × 10 组，初始上限 510 rpm，t 为 0 基毫秒。名义 +229/+331 ms 的 t100 为 809/835 ms。负载 +8% 时分别为 920/950 ms，均发生 4 次重新推进。+331 ms 组在 +315 ms 已交接，+339 ms 才重新推进。必须记住本压力目标下的推进经历，不能要求变化沿当拍 `pushActive=true`。也不能把 +315 ms 已发生的退出计作 +331 ms 提档引发的振荡。

**两种判据必须分别验证。** 用历史型往复的 300 rpm、50 ms、10 bar 判据重新扫描，实机 A/B/C 分别为 3/7/0 对，旧算法的 20 组模型却全为 0 对。负载 +8% 时，+229 ms 组四次恢复首拍的目标增量约为 489～571 rpm，+331 ms 组约为 544～567 rpm。模型有大幅回升，局部压力幅度未达到实测事件门槛。组合测试必须能由这两个旧版反例触发失败，不能只断言事件为零。

### 1.1 触发和退出契约

| 当前扫描 | 行为 |
|---|---|
| 首拍、新命令、低压转高压或目标升高 | 清上次过渡并建基线，保持原入口。发生推进时记录本目标的推进经历。已触发事件内的降目标按下面的退出约束处理 |
| 同一直接 PressureHandle 命令（手动结束、HOLD 方向）、同一高压目标、已推进且尚未进入稳定保压 | 当 `segment->maxFlow` 与保护前有效上限均较上拍增加时触发一次。允许在推进中或交接后 PI 阶段触发 |
| 重复写相同目标和上限 | 不触发新事件，不重启斜坡、恢复预算或参考轨迹 |
| 已触发后继续提档或连续多次微调 | 只更新目的上限。以最近一次实际下发的本轴流量请求为起点，保持每拍增量约束 |
| 降档或上限受限 | 降低上限立即生效，不能借降档反向跳升。取消旧补偿。事件预算与稳定历史继续保留。降额前后分开限斜率，不能将已降额值再次乘降额比例 |
| 达压后稳定保压，目标未变 | 已触发事件时结束上升过渡与补偿，普通纹波不能重启推进。持续掉压交由原有诊断和工艺异常流程处理。无提档的历史路径不加新锁定 |
| 同目标暂时出现 reliefActive | 暂停正向过渡，撤销跟踪，优先允许原有反向调节。保留本目标事件历史、次数、耗时及保压锁定。解除时按最终输出重新接入 |
| 目标下降、退出高压、Stop、轴失能、故障、换段或失去所有权 | 按 Task 3.5、5.6 处理当拍输出后清新增状态，不携带前段补偿。换命令不把上一持有者的请求当作新命令上限 |
| 无提档的固定上限、其他控制器、非目标机构或配置不完整 | 保持原路径。原控制器的推进判据、积分、调试槽与输出不受新增状态干预 |

**机构范围的建议实现。** 当前 ST 将机型 105 映射到五点曲肘类型并写入几何，C 库的 `mechanismType` 只表示机构类别。为满足原规格的 105 范围且不扩展接口，首版用已校验的 [机构池原始配置](../../../include/toggle_mechanism_pool.h)与 [105 现有几何](../../../iec/FB_HydAxis.st#L279)逐字段匹配，在新段初次检查和候选上调时核对。此处识别既有机械配置，不能据此识别操作来源。定制几何不自动覆盖，同几何配置行为相同。若现场 105 参数与仓库模板不同，先核实实际几何和影响范围，再扩大适用集，不放宽为“所有压力轴”。

### 1.2 文件边界与顺序

| 文件 | 职责 |
|---|---|
| `scripts/pressure_loop_sim.py`、`tests/test_clamp_flow_step_sim.py`（新增） | 沿用原 `toggle` 和 10 个扰动对象，增加独立的提档对照入口。保留默认输出和旧控制器 |
| `scripts/clamp_flow_step_metrics.py`、`tests/test_clamp_flow_step_metrics.py`（新增） | 历史波形读取、事件计数和窗口边界的自动化验证。无现场文件时合成用例仍可运行 |
| `tests/test_pressure_push_closed_loop.c`、`tests/test_toggle_flow_percent_integration.c`、`tests/fixtures/toggle_105.h`（新增） | 复用 `configure_fb`、`live_target`、`scan` 和对象，新增 105 配置、连续上限更新、名义与干扰用例 |
| `tests/test_pressure_controller.c`、`tests/test_pressure_stop_output.c`、`tests/test_motion_interface_unit.c` | 单步判据、积分保护、Stop、同票更新和抢占 |
| `include/pressure_controller.h`、`include/hyd_config.h` | 每轴运行状态、内部输入及经筛选的有单位常量。不得增加按钮或点动来源输入 |
| `include/ramp_controller.h`、`src/ramp_controller.c`、`tests/test_pressure_ramp_time.c` | 保留原轨迹接口，增加仅在事件期使用的正向动态速率上限 |
| `tests/test_mode_switch_bumpless.c`、`tests/test_toggle_mechanism_pool.c`、`tests/test_hydaxis_p0_contract.py` | 宿主尺寸核算和 PLC 105 几何一致性 |
| `src/motion_control.c` | 识别机械配置与有效上限，传递上一拍限幅后本轴请求，保证控制、参考与最终限幅一致 |
| `src/pressure_controller.c` | 交接跟踪、受限恢复、保压退出、抗饱和和复位 |
| `CMakeLists.txt` | 登记新 Python 合成测试。复用已有 C 测试目标。若拆出独立 C 测试，须同时注册可执行文件和 CTest |
| `docs/superpowers/plan/2026-12-14-clamp-high-pressure-flow-step-results.md`（实施后生成） | 保存实测、旧版对照、各阶段仿真、测试与现场验收状态，分清已测和未测 |

调用链从 [IEC 连续上限更新](../../../src/motion_interface.c#L713)到 [ApplyLiveUpdate](../../../src/motion_control.c#L5395)，再到 [压力上限](../../../src/motion_control.c#L3635)、[推进与参考生成](../../../src/motion_control.c#L2753)、[PI 与输出](../../../src/pressure_controller.c#L1250)、[最终本轴请求](../../../src/motion_control.c#L3834)。同方向在线更新原地覆盖活动段，不能依赖段初始化来检测提档。不要修改 XML 或 HMI 来绕过这条路径。

## 2. 实施任务

### Task 1 · 固化原始证据与往复计数器

**文件** · 新建 `tests/test_clamp_flow_step_metrics.py`，新建 `scripts/clamp_flow_step_metrics.py`，修改 `CMakeLists.txt`。复用 `tests/pressure_replay.c`，不改变其单一上限语义。

**接口** · 新增 `flow_step_events(u_rpm, pressure_bar) -> list[tuple[int, int]]`。输入为同长 1 ms 数据，输出为每次下降起点与首次恢复拍的零基序号。检测使用标准 Python 序列，合成测试不依赖现场文件。

- [ ] **1.1 记录原始状态。** 在仓库根目录执行下列命令，记录提交号、已注册的测试和轴池占用。先确认三个 CSV 可读。现场目录当前未被 Git 跟踪，缺失时不可把实测核对记为通过。

```bash
git status --short
git rev-parse --short HEAD
wc -l docs/data_deg/1214/*.csv
cmake --preset unixgcc
cmake --build --preset unixgcc
ctest --test-dir out/build/unixgcc -N
./out/build/unixgcc/test_fb_pool_budget
```

- [ ] **1.2 旧版回放。** 原样执行[规格 §4.2](../../2026-12-14-clamp-high-pressure-flow-step-spec.md#L176)的两组 Bash 回放。按 `u[t]` 对 `speed_rep[t−1]` 对齐，比较 A 的 332～444 ms、B 的 230～486 ms。验证 A 下降沿 343/378/420、恢复沿 367/403/444，B 下降沿 241/274/310/346/383/422/463、恢复沿 265/300/335/371/408/447/486。平均绝对误差按两位小数约 0.94/0.22 rpm。保留固定 40% 和 A 的 t=−1 压力命令补值说明。
- [ ] **1.3 先写计数器测试。** 使用 `unittest`，以下断言放入测试方法。额外验证 299 rpm、9.99 bar、恢复差 21 rpm、间隔 51 拍均不计，长度不等及非有限值抛出 `ValueError`。先执行 `python3 -B tests/test_clamp_flow_step_metrics.py`，预期缺少新函数。

```python
u = [680, 680, 380] + [380] * 48 + [660]
p = [110, 110, 100] + [100] * 48 + [110]
assert flow_step_events(u, p) == [(2, 51)]
assert flow_step_events(u, [110] * len(u)) == []
assert flow_step_events([680, 380, 680, 380, 680],
                        [110, 100, 110, 100, 110]) == [(1, 2), (3, 4)]
```

- [ ] **1.4 实现并复核计数。** 对局部高点平台取最后一拍 `i`，检查 `i+1…i+50` 内从该高点累计下降 ≥300 rpm 后首次回到距高点 ≤20 rpm 的拍 `j`，要求 `P[i:j+1]` 峰峰值 ≥10 bar。记录 `(i+1,j)`，从 `j` 继续找下一次，不重叠重复计数。未形成事件则前移一拍。额外输出所有推进状态沿、正负最大单拍变化，防止略低于阈值的往复漏报。控制代码不得使用这个离线判据。
- [ ] **1.5 登记合成测试，单独核对实测。** 合成测试使用标准库独立模块 `scripts/clamp_flow_step_metrics.py`（新增），由模拟器和测试共同导入 `flow_step_events`。测试从 `Path(__file__).resolve().parents[1] / "scripts"` 加入搜索路径。实测仅在显式 `--recordings docs/data_deg/1214` 运行，文件缺失返回非零。以规格 §2 规定的高压半开区间，取泵目标 ×10、压力原值。A/B 断言 3/7 对，C 断言 0 对。

```cmake
add_test(NAME test_clamp_flow_step_metrics
         COMMAND python3 -B ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_clamp_flow_step_metrics.py)
```

```bash
cmake --preset unixgcc
ctest --test-dir out/build/unixgcc -R '^test_clamp_flow_step_metrics$' --output-on-failure
python3 -B tests/test_clamp_flow_step_metrics.py --recordings docs/data_deg/1214
```

- [ ] **1.6 审阅与提交。** 确认计数器能识别边界，真实波形保持只读。建议提交 `test: lock clamp pressure flow-step event baselines`。

### Task 2 · 先用闭环模型分开验证三项改动

**文件** · 修改 `scripts/pressure_loop_sim.py`，新增 `tests/test_clamp_flow_step_sim.py`。使用已有 `scripts/plants/clamp-org-1126.json`，不重新拟合对象。

**接口** · 新增 `run_flow_step(rec, plant_kw, step_ms, variant, *, rise_ms, track_ms, recovery_ms, max_recoveries=2, recovery_scans=500, stable_scans=50, scans=1800) -> dict` 和 `toggle-step` 子命令。`variant` 取 `fixed30/fixed40/legacy/rise/track/full`，依次代表两个固定对照、原阶跃、只限上升、再加交接跟踪和完整方案。仿真输出包含 `pressure, rpm, pushing, events, t100, peak, s2, ripple500, max_up, max_down, retries, rejoin, raw_cap_rpm, positive_tracking, braking`。额外返回逐拍的恢复沿、原始上限、正跟踪量和制动状态。恢复预算默认值仅供离线初筛。仿真选择项不得成为运行库的模式位。

- [ ] **2.1 先写固定对照与动态旧版用例。** 测试中从项目根目录导入 `scripts/pressure_loop_sim.py`，先调用 `load_plant`，再设置 `PLANT["g"]=1000/(50*0.95)`，用 `toggle_record(str(csv),120,15)` 生成 `rec`。运行 `python3 -B tests/test_clamp_flow_step_sim.py`，先确认失败于新入口缺失。

```python
for step_ms, t_nom, t_heavy in [(229, 809, 920), (331, 835, 950)]:
    for kw, expected in [({}, t_nom), ({"load": 1.08}, t_heavy)]:
        row = run_flow_step(rec, kw, step_ms, "legacy",
                            rise_ms=80, track_ms=12, recovery_ms=80)
        assert abs(row["t100"] - expected) <= 1
        assert row["retries"] == (4 if kw else 0)
        assert row["events"] == []  # 历史型压力振荡判据在这些模型上不敏感
        if kw and step_ms == 331:
            assert not row["pushing"][330] and row["pushing"][339]
```

- [ ] **2.2 实现旧版基线。** 原 `toggle` 行为不变。复用 [cmd_toggle](../../../scripts/pressure_loop_sim.py#L1165) 中的初始化、压力参考、积分初值和 `toggle_metrics`。每行创建全新的 `PushController` 和 `TogglePlant`，不得在工况之间带入状态。按下式在 `ctrl.step` 前更新上限，推进次数按布尔上升沿统计，不含首次进入。压力取对象推进后 `plant.meas()`，t100 未达到或达压后没有完整 500 ms 观察窗时返回失败。

```python
cap_rpm = 510.0 if k < step_ms else 680.0
if variant == "fixed30":
    cap_rpm = 510.0
elif variant == "fixed40":
    cap_rpm = 680.0
ctrl.omax = cap_rpm / ctrl.g
rpm[k] = ctrl.step(120.0, plant.meas())
plant.step(rpm[k])
pressure[k], pushing[k] = plant.meas(), ctrl.pushing
```

- [ ] **2.3 先为后三种变体验证方向性。** `rise` 在上调首拍不得直接增加 170 rpm，降档同拍满足上限。`track` 在预测制动余量不足时正补偿必须为 0。`full` 在满足第 15 拍再推进条件时，输出增量仍不得超过恢复步长。用以下约束作为新分支初始失败断言。`G` 为实际泵速增益，所有调节量以 L/min 计算，时间以 1 ms 拍计。

```python
assert rpm[step_ms] <= max(0.0, rpm[step_ms-1]) + 170.0 / rise_ms + 1e-3
assert (rpm <= raw_cap_rpm + 1e-3).all()
assert (positive_tracking[braking] == 0).all()
assert (rpm[rejoin] <= np.maximum(0.0, rpm[rejoin-1]) + 170.0/recovery_ms + 1e-3).all()
```

`raw_cap_rpm` 为每拍原始正向上限数组，`braking` 是制动余量不大于 0 的布尔数组，`rejoin` 是受控恢复首拍的整数索引数组。用单步合成输入确保至少命中一次制动和一次恢复，避免空数组使断言无效。

- [ ] **2.4 只在新入口实现 Task 3～5 的同一事件与状态规则。** 模型中的 `ctrl.omax` 仍是工艺硬上限。参考速率、首轮推进与 PI 上限分别照 Task 3 处理，跟踪项进入抗饱和求和，恢复沿受 Task 5 限制。仿真对象没有可信的模板速度和伺服跟随许可位，默认禁止基于它们额外加油。不得把未来位置、模型内部锁紧行程或预知的谷底时间喂给控制器。
- [ ] **2.5 先筛选再验证。** 斜率与跟踪时间取下列组合。恢复次数、预算、稳定窗口按 Task 5.4 的试验集在通过初筛的组合上复核，筛选次序为保护无退化、振荡事件为零、最差 t100、最大超调和纹波。 用 `rise_ms={20,40,80}`、`track_ms={6,12,24}`、`recovery_ms={20,40,80}` 作为首批离线候选。等效斜率按 170 rpm / 候选时间计算，实际事件幅值任意，禁止在 C 中按 30% 或 40% 判断。以恢复次数 2、累计 500 拍、稳定 50 拍作模型初筛起点，正式筛选不得只验证默认组合。先试标称与负载 +8%，再用 `toggle_robust()` 全部 10 个对象检验。模型及 C 采用同一组参数。输出每组最差值及对应工况，保留不达标行，禁止为了过关修改指标或裁掉样本。

```bash
python3 -B tests/test_clamp_flow_step_sim.py
python3 -B scripts/pressure_loop_sim.py --plant scripts/plants/clamp-org-1126.json \
  toggle-step docs/data_deg/1214/vofa_waveform_20261209_143101_auto-normal.csv \
  --step-ms 229 331 --variants fixed30 fixed40 legacy rise track full --sweep
```

- [ ] **2.6 审阅筛选结果并提交模型对照。** 新旧输出在提档前一致，事件计数、恢复次数、峰谷、延迟与保压均有证据。固定 30% 原有最坏 1049 ms 如实标为对照失败。若无可行候选，继续在模型内检查交接和恢复，不把猜测参数写入生产代码。建议提交 `test: compare clamp flow-step control variants across ten plants`。

### Task 3 · 识别段内上调，约束有效上限

**文件** · 修改 `include/pressure_controller.h`、`include/hyd_config.h`、`src/motion_control.c`、`src/pressure_controller.c`、`tests/test_pressure_push_closed_loop.c` 和 `tests/test_motion_interface_unit.c`。同步修改 `include/ramp_controller.h`、`src/ramp_controller.c`、`tests/test_pressure_ramp_time.c`、`tests/test_mode_switch_bumpless.c`、`tests/test_toggle_mechanism_pool.c`、`tests/test_toggle_flow_percent_integration.c`、`tests/test_hydaxis_p0_contract.py`，新建 `tests/fixtures/toggle_105.h`。不改 `HYD_LiveUpdateRequest`、`HYD_MotionSegment` 或 IEC 接口。

**接口** · 在 `HYD_PressureControllerState` 末尾增加内部 `HYD_PressureFlowStepState flowStep`，由现有 `ClearState/InitState` 统一清空。新增内部函数 `HYD_PressureController_PrepareFlowStep`，每拍只调用一次。新增状态记录流量变化和压力交接进度，不存操作来源。下列为拟定签名，字段用途见 Task 4、5。

```c
typedef struct {
    HYD_REAL target, rawCap, hardCap, admitted, lastApplied, preRequest;
    HYD_REAL gap, lastIntegral;
    HYD_UINT16 stableScans, recoveryScans, trackLeft;
    HYD_UINT8 recoveries;
    HYD_BOOL valid, sawPush, active, rising, recovering, settled, exhausted;
    HYD_BOOL capReduced, reverseMotion, reached, wasLimited, reconnect;
} HYD_PressureFlowStepState;

HYD_REAL HYD_PressureController_PrepareFlowStep(
    HYD_PressureControllerState *state, HYD_REAL target, HYD_REAL rawCap,
    HYD_REAL hardCap, HYD_REAL lastApplied, HYD_REAL gain, HYD_BOOL eligible);
```

- [ ] **3.1 测试先行。** 复用 [闭环测试初始化](../../../tests/test_pressure_push_closed_loop.c#L102) 和 [105 几何夹具](../../../tests/test_toggle_flow_percent_integration.c#L25)。将现有 `bind_105` 抽到仅测试用的 `tests/fixtures/toggle_105.h`，两个测试文件均包含它，不能在已分配其他轴的测试中重置机构池。新增 `live_cap`，用同票 `HYD_LIVE_UPDATE_MAX_FLOW` 连续更新。已有 `live_target` 保持原测试用途。

```c
static void live_cap(HYD_MotionControlFB *fb, HYD_REAL rpm) {
    HYD_LiveUpdateRequest req = {0};
    req.flags = HYD_LIVE_UPDATE_MAX_FLOW;
    req.ownerKind = fb->_directOwnerKind;
    req.ownerTicket = fb->_directOwnerTicket;
    req.maxFlow = rpm / (HYD_REAL)GAIN;
    assert(HYD_MotionControlFB_ApplyLiveUpdate(fb, &req));
}
```

- [ ] **3.2 验证失败。** 在 `run_case` 的独立变体中取高压初始 510 rpm，分别在 +229、+331 ms 调 `live_cap(&fb,680.0f)`。对保持在推进区的合成压力也做单步测试。仅在明确处于推进且未触发制动的夹具中，首拍要求 `510 < n < 680`。若对象提前交接，改看事件及上升上界，不要求泵速必升。先在旧版捕获 510 → 680 单拍违反约束。

```bash
cmake --build --preset unixgcc --target test_pressure_push_closed_loop test_motion_interface_unit
ctest --test-dir out/build/unixgcc -R '^(test_pressure_push_closed_loop|test_motion_interface_unit)$' --output-on-failure
```

- [ ] **3.3 明确候选范围。** 在 `src/motion_control.c` 用 `static HYD_BOOL HYD_IsClamp105Geometry(const HYD_MotionControlFB *fb)` 检查 `HYD_MECHANISM_FIVE_POINT_TOGGLE` 和 `HYD_ToggleMechanismPool_GetRaw(fb->mechanismSlot)`。按 `lr,lf,lpf,lpk,ld,hf,hm,dc,sm,xHandoff,sigmaK,signB,tauS,sigmaC` 对照 `260,323,190,100,125,200,170,580,450,0,−1,−1,−1,−1`。仅比较可精确表示的配置常量，禁止比较结构体填充字节。加测试分别传入 105、另一有效几何、空槽与直压轴，再从 ST 的 105 配置读取同组常量核对，防止模板变更后静默失配。
- [ ] **3.4 在控制扫描内识别提档。** `eligible` 仅用于结构资格，要求 105 配置、`HYD_SEGMENT_SOURCE_DIRECT`、当前 `HYD_DIRECT_CMD_PRESSURE_HANDLE` 和非零有效命令票、`HYD_END_MANUAL`、`segment->direction == HYD_DIRECTION_HOLD`、`HYD_PRESSURE_CONTROLLER_PI`、模型路径有效、参数 44 正且 `T≥参数44`。[IEC 压力入口](../../../src/motion_interface.c#L301) 固定 HOLD。这里的手动结束是段结束条件，并不代表手动操作。排除公开 C API 的 EXTEND/RETRACT 定向压力段、配方、定时段和 `HYD_END_PRESSURE`，避免改写压力结束语义。使用 `segment->targetPressure`，不可用内部 `rampedPressure`。同目标的暂时 `reliefActive` 不属于结构失效。每次在 `UpdatePush` 前记录上拍 `pushActive`，目标未变时保留 `sawPush`。同票多次写只消费控制扫描看到的最终有效值，错票请求不得修改持有者状态。新票或已完成命令重新激活由 Prime 清理，同票 Hold 见 5.6。 构造同一 105 配置、相同 30% → 40% 输入和 `HYD_END_MANUAL` 的 C 直接压力段，分别以 EXTEND 和 RETRACT 运行，验证 `flowStep.active=false`，泵速、参考和软限位响应与旧版逐拍一致。

```text
Qraw  = segment.maxFlow
Qhard = min(Qraw, HYD_MotionControlFB_GetPressureModeMaxFlow(fb))
Qpre  = max(0, 上拍本轴进入输出保护前的泵流量请求)       # 只用于保护前计算
Qlast = max(0, fb->_lastCommandedFlow)                # 只用于保护后正向增长约束
rise  = 同一目标且已有推进经历且未稳定保压，Qraw 和 Qhard 均比上拍大
若首次、新目标上升或不适用，按原路径计算并建基线。已触发事件后降目标先处理退出拍
若 rise，置 active 和 rising。首次上升起点取 min(Qpre, 上拍 Qhard)，途中再提档不重置
rising 时 Qadmit = min(Qhard, 上拍 Qadmit + Rup × 0.001 / G)，第一拍用上行起点替代上拍 Qadmit
Qhard 下降时置 capReduced，立即钳至 min(上拍 Qadmit, Qhard)，本拍禁止增加
若新上限仍高于钳制值，下一拍继续受控上升。无上升限制时 Qadmit = Qhard
先比较再保存 T、Qraw、Qhard、Qadmit、Qlast。达到 Qhard 后更新 rising，保留本拍限斜率资格
```

用独立的 `HYD_BOOL rising` 记录上升尚未完成。`active` 表明本目标曾发生符合条件的提档，供后续交接与恢复使用。`Rup` 是 Task 2 选出的 rpm/s，`G` 从 `HYD_MotionControlFB_GetEffectivePumpConfig` 得到。在 `include/hyd_config.h` 用 `#ifndef` 保护 `HYD_CLAMP_RISE_RPM_S`、`HYD_CLAMP_RECOVERY_RPM_S`、`HYD_CLAMP_TRACK_SCANS`、`HYD_CLAMP_STABLE_SCANS`、`HYD_CLAMP_MAX_RECOVERIES`、`HYD_CLAMP_RECOVERY_SCANS`，值取通过 Task 2 的组合。无效配置沿用现有故障处理，不计算除法。首版按现有压力控制器固定 1 ms 积分时基，不以函数被调用的次数代替扫描数。
- [ ] **3.5 分两处接入上限。** 先按原 `Qhard` 调用 `HYD_ResolvePressureProfileLimits`，原始段上限只读。`PrepareFlowStep` 保存当拍 `Qadmit`，在 [压力输入](../../../src/motion_control.c#L2785)中给 `pressureInput.outputMax` 使用，推进和 PI 同时受约束。上升及恢复的输出终值统一按下文处理。

**参考轨迹。** [LatchProfile](../../../src/ramp_controller.c#L88)只在目标/时间变化或强制交接时锁存。锁存及交接种子继续取原 `Qhard` 边界，不把过渡期间的小上限永久锁住。另用 `Qadmit` 调用现有 `HYD_ResolvePressureProfileLimits` 得到本拍 `riseRate`。给 `include/ramp_controller.h` 和 `src/ramp_controller.c` 增加 `HYD_RampController_ExecuteProfiledCappedWithDt`，参数与原 `ExecuteProfiledWithDt` 相同，仅在输出指针前插入 `HYD_REAL liveRiseRate`。共用内部实现，原函数不启用动态约束。仅在事件期、PI 参考上升且正向速率有效时，在 [slopeTarget 计算后](../../../src/ramp_controller.c#L134)执行 `slopeTarget = min(slopeTarget, liveRiseRate)`，沿用原加速、制动限制与延迟线。禁止为刷新上限强制重置锁存，禁止压低负向卸压斜率或改写实测推进参考。用相同目标和时间连续输入较小、较大、再较小的有效上限，检查正向速率逐拍受较小边界约束，放宽时按原加速度恢复，`profileDecel` 与锁存的原边界不被重写。

**输出保护。** 在[当拍诊断](../../../src/motion_control.c#L3674)及 Task 4.4a 的正补偿裁决之后、调用输出限幅器之前，将本轴 `preRequest` 更新为本拍保护前的 `pumpOutput.commandFlow`，之前的控制计算读取的是上一拍的 `preRequest`，在 [降额、软限位及过零保护后](../../../src/motion_control.c#L3808)、写回前，对正向请求执行以下取小。只削减正值，反向卸压、零值与 Stop 不得被平滑延迟。同步更新 `pumpOutput.commandFlow`、`pumpOutput.pumpSpeed`、`HYD_LIMIT_FLAG_FLOW`，沿用后续的参考发布和 `_lastCommandedFlow` 写回。不要把 `Qlast` 反送给保护前的斜坡递推。 仅在本次活动事件及其降档、退出、重接过渡中生效。未触发事件的普通降档仍走原限幅器。若完全没有过渡，必须绕过新增浮点运算，保留旧版输出和标志。

```text
Qafter = 已执行原保护与过零处理的本拍正向请求
提档期间、恢复期间或解除保护重接时，以各自适用的最小正向步长 Δ 计算
Qfinal = min(Qafter, Qhard, Qadmit, Qlast + Δ)
已触发事件内降档或目标降低的当拍，Qfinal = min(Qafter, Qhard, Qadmit, Qlast)
无上述限制时沿用原输出。达上限的最后一拍仍执行增长约束
```

上调使用 `Rup/G×0.001`，恢复使用 `Rrec/G×0.001`，两者同时出现时取小。记录 `wasLimited`，持续降额时原保护只执行一次，解除降额后设置 `reconnect`，按 `Rup` 从 `Qlast` 受控增长直至本拍上界不再截断原请求。若受限恢复或上升结束时最终增长约束仍在削流，也保持 `reconnect` 直至追上，制动和卸压始终优先。若活动事件降至仍属于高压的较低目标，先禁止旧推进直接携带满流量，清旧跟踪和预算，以实际输出建立仅向上的重接约束，新的目标按原制动判据重新计算，禁止下一拍补跳。若目标转低压或零，结束本事件，仍允许原路径立即向下或反向卸压。 同目标暂时卸压和同票 Resume 重新接入时也用此规则，但 Resume 首拍的零值取源按 5.6b 覆盖。仅保护前的上限变化记录进入斜坡，不能将下游降额解除误判为新的工艺提档。

- [ ] **3.5a 先用反例验证。** 上限 680→600 rpm、已允许 520 rpm 时该拍不得超过 520。目标 120→110 bar 而实测 80 bar 时不能因旧推进仍有效跃升。提档和恢复各注入连续 100 拍 50% 降额，保持推进且无其他限幅，最终请求应跟随保护前请求的一半，不得逐拍再减半。解除时首拍和后续受增长上界约束。对初始 510 rpm、步长 2 rpm，错误递推会产生约 256、129、65.5 rpm，测试必须排除。
- [ ] **3.5b 检查尺寸。** 基线宿主 3584 B，短枚举 3312 B × 16 = 52,992 B。记录新增状态前后 `sizeof`、对齐和目标编译映射。以实测宿主增量同步核算 [3584 B 断言](../../../tests/test_mode_switch_bumpless.c#L696) 与 [3536 B 基准及遥测增量](../../../tests/test_toggle_mechanism_pool.c#L7)，只计本次必需字节，保留两种遥测分支和 64,512 B 硬限制。新增状态优先复用空隙，不以删除断言或减少轴数解决超限。
- [ ] **3.6 复测与提交。** 先执行 `cmake --build --preset unixgcc`，再运行 `ctest --test-dir out/build/unixgcc -R "test_pressure_ramp_time|test_mode_switch_bumpless|test_toggle_mechanism_pool|test_fb_pool_budget|test_toggle_flow_percent_integration|test_hydaxis_p0_contract" --output-on-failure`，确保修改后已重建这些目标。测试实际 `PressureHandle` 的 `CONTINUOUSUPDATE` 入口，低压 → 高压同拍改目标与上限、固定 30/40、同拍多次写、单独升/降档、错票更新及降额恢复。将同一输入在不同上层操作标签下重放，不应产生任何库端差异。未提档下以同一编译配置逐拍比较旧版泵目标、参考、积分与状态，不能只看 t100。建议提交 `feat: limit in-segment pressure flow-cap rises on the 105 clamp`。

### Task 4 · 推进交接跟踪与抗饱和

**文件** · 修改 `src/pressure_controller.c`、`src/motion_control.c`、`include/pressure_controller.h`、`include/hyd_config.h`、`tests/test_pressure_controller.c`、`tests/test_pressure_push_closed_loop.c`。复用 Task 3 的 `src/ramp_controller.c` 动态上界，保持旧预测公式、参考初始化与延迟线。

**接口** · 消费 Task 3 的 `flowStep`、`Qadmit`、`lastApplied` 和 `HYD_PressurePushAction`。新增 `static HYD_REAL HYD_FlowStepTracking(HYD_PressureControllerState *state, HYD_REAL measured, HYD_REAL baseFlow, HYD_REAL cap, HYD_REAL gain)`，返回本拍的有限跟踪项，单位 L/min。直接使用 `trackLeft` 倒计时。

- [ ] **4.1 锁定制动时刻。** 在 `tests/test_pressure_controller.c` 复用 `make_push_input`、`make_model_segment`、`fill_model_input`。向 `UpdatePush` 输入实测越界前后两拍，验证当拍仍为 `HANDOVER`、积分不突破限幅，而且新增状态确实记录了交接。旧实现应在新增状态断言处失败。下式通过反求上拍滤波值构造本拍 285.72 bar/s。B 组代入 `99.845、101.0251、567.38`。

```c
HYD_PressureControllerState s;
HYD_PressurePushOutput out;
HYD_PressurePushInput in = make_push_input(120.0f, 112.6429f, 111.672f);
HYD_PressureController_InitState(&s, 111.672f, 32.3f, 0.0f);
s.pushActive = true;
s.flowStep.valid = s.flowStep.sawPush = s.flowStep.active = true;
s.flowStep.target = 120.0f;
s.flowStep.lastApplied = 32.3f;
s.pushRate = (285.72f - 0.1f * (112.6429f - 111.672f) * 1000.0f) / 0.9f;
HYD_PressureController_UpdatePush(&s, &in, &out);
assert(out.action == HYD_PRESSURE_PUSH_HANDOVER && !s.pushActive);
assert(s.flowStep.trackLeft > 0U);
assert(fabs(s.referenceDelay[0] - 112.6429f) < 1e-3f);
```

- [ ] **4.2 运行红灯。** `cmake --build --preset unixgcc --target test_pressure_controller && ./out/build/unixgcc/test_pressure_controller`。另覆盖同样的压力轨迹且 `active=false`，要求与原版给出的 `seedPressure/seedRate` 相同。
- [ ] **4.3 将补偿和积分分开。** 在交接分支只启动有限跟踪窗口，保留原 `HYD_StopPush`、延迟线和制动。首次进入 PI 时计算一次 `gap`，不循环重算未实现的正差。使用本拍更新后的 `pushRate`。下式为首轮模型和 C 的共同计算规则，`Ntrack` 取 Task 2 选中值，`D` 复用 `HYD_PushBrakeDistance`，绝不延后其控制权。

```text
base = Qff + P项 + 限幅后的当前I项 + D项 + 原跟踪项 + 纹波项
gap  = clamp(Qpre, 0, Qadmit) − base    # 无降额时与上拍最终请求核对，限幅不一致时禁正补偿
m    = T − P实测 − D(max(pushRate,0))
w    = trackLeft / Ntrack                            # 每拍减一，到零清 gap
候选 = w × gap
若 m ≤ 0 则只抑制当拍的正补偿，保留倒计时。降档、降额或重接时直接作废跟踪窗口
若 m > 0 且仍有正向耗流证据，则正补偿最多为
    min(候选正部, max(0, min(Qpre, Qadmit) − base))
负补偿只允许降低正向请求，下界为 −max(base,0)，不得引起反转
发生卸压、目标下降、最终保护削流或窗口结束时丢弃剩余差额
```

交接首拍由同一制动式触发，故必有 `m≤0`，正补偿为零。后续 `m>0` 时再判断。首轮代理条件为 `pushRate≤0`、压力落后当前内部参考且上拍仍有正向执行请求。用已存在的 `fb->_motionRate` 与锁模坐标系核对位置趋势。明确反向、方向不可信、位移无效或未接时禁止正补偿，`reverseMotion` 表示此否决，默认否决。禁止把无方向记忆的 `_lastActiveDirection` 当作工艺来源。模型默认按缺少位移处理，另加有效方向的合成测试。交接前一拍若 `Qpre` 与实际执行值受保护影响不一致，取消差额，不能把受限实际值在控制器内再次乘降额系数。

- [ ] **4.3a 证明跟踪有效。** 用合成轨迹令首拍 `m≤0`，随后压力回落且位移继续合模。令 `Qlast=Qpre=20`、`base=12`、`Qadmit=25` L/min，检查首拍正跟踪为 0、下一拍令 `Qpre=Qlast=12`、`base=9` 且余量和合模趋势均满足，要求 `0 < trackingTerm ≤ 3`、窗口结束为 0。再以同一输入注入反向位移及降额，均须无正补偿。若有位移证据时 `track` 与 `rise` 始终相同，应报告该分支无效并修订，不能仅通过空用例放行。
- [ ] **4.4 对齐控制输出和积分。** 新增跟踪项在 [积分候选与最终求和](../../../src/pressure_controller.c#L1329)前加入一次 `trackingTerm`，两次求和使用同一个值。原 `trackingRequested` 首拍优先，新增项不叠加。保留原正负转速、卸压、积分限幅、纹波冻结和 `Debug 2/3/6/7` 语义。禁止把整个流量差写进积分。记录计算前的积分 `lastIntegral`，若最终降额或限幅使同向积分加深饱和，则仅撤销本拍该方向的增量，允许退积分。下一拍用最终本轴请求核对已执行值，不用共享泵反馈或控制器内尚未限幅的 `previousOutput`。 在 `pumpOutput.commandFlow` 已经过保护、换向及最终约束、尚未写入 `_lastCommandedFlow` 之前，若 `active` 且本拍 PI 有积分更新，用 `(I新−I旧)×(Q控制请求−Q最终)>0` 判断加深饱和。同步状态和上报的积分值。跳过推进、原始初始化跟踪、卸压、Stop 和故障分支。

- [ ] **4.4a 在首次降额拍撤销候选正补偿。** 不能等到下一拍的 `wasLimited`。执行次序是控制器、[当拍诊断](../../../src/motion_control.c#L3674)、[限幅器](../../../src/motion_control.c#L3776)、过零与最终增长钳制。控制器产生正补偿候选时，同拍保存“无新增跟踪”的备选流量，复用同一份前馈、P 项、积分更新前的状态与原限幅，不重新运行控制器。用 `HYD_PressureControllerOutput` 内部暂存 `HYD_REAL positiveTrackCandidate, untrackedFlow`，每拍默认清零。`untrackedFlow` 用去除新增项、冻结本次正向积分增量的结果，经原正反向限制得到。不得从已经饱和的输出简单扣减候选量。

```text
先用控制器候选走一遍原诊断，取本拍 protectionAction，不降低已有保护级别
若本拍为 DERATE 或 STOP 且 positiveTrackCandidate > 0
    撤销候选，清 gap 和 trackLeft，回退任何加深饱和的积分增量
    将正向请求上界改为 max(0, untrackedFlow)，只允许进一步取小
    同步压力输出、跟踪量、反馈项、限幅标记、Debug 3 和本轴请求流量/转速
以撤销后的请求填入 limiterInput，记录 preRequest
原输出保护只执行一次。STOP 仍为零。任何负向卸压仍由原策略处理
```

手动压力段方向为 `HYD_DIRECTION_HOLD`，[现有软限位比例](../../../src/output_limiter.c#L484)在此方向为 1。保留其他方向原逻辑，不再调用一次有状态限幅器。真实 `Cycle` 测试以诊断首次进入降额的拍号对齐，使用配对的无正补偿对照。合成算例为基础请求 12、正补偿 3 L/min，首次 50% 降额应至多 6 L/min，不能得到 7.5 L/min。同步断言本拍无正补偿、积分不再增长、下一拍无残余，连续降额与解除后再跑 Task 3.5a。
- [ ] **4.5 复测。** 两个实测触发拍、余量为零、余量恢复、负差、原始 PI 已请求反转、保护降额、零目标、二次交接均覆盖。对非触发分支保持原跟踪与积分行为。确认跟踪窗口从激活至结束单调倒计时，结束后 `gap=0`，不得保留稳态偏置。

```bash
cmake --build --preset unixgcc --target test_pressure_controller test_pressure_push_closed_loop test_mode_switch_bumpless
ctest --test-dir out/build/unixgcc -R '^(test_pressure_controller|test_pressure_push_closed_loop|test_mode_switch_bumpless)$' --output-on-failure
```

- [ ] **4.6 审阅与提交。** 比较在相同输入下旧版和新版的首次制动拍、最大降幅与积分轨迹。建议提交 `feat: track applied flow across pressure push handover`。

### Task 5 · 受限恢复、保压退出和异常中止

**文件** · 修改 `include/hyd_config.h`、`src/pressure_controller.c`、`src/motion_control.c`、`tests/test_pressure_controller.c`、`tests/test_pressure_push_closed_loop.c`、`tests/test_pressure_stop_output.c`。确认 [运行状态复位](../../../src/safety_state_manager.c#L23)已覆盖故障和禁用，避免重复清理旧控制器。

**接口** · 复用 `HYD_PressureController_UpdatePush` 的 `targetRaised`、`pushLagCount`、`pushActive` 与 `flowStep`。只在已触发事件的同目标下约束重新进入，首次推进输出与无提档行为维持原值。

- [ ] **5.1 写恢复失败测试。** 参照 `test_push_reenters_after_dwell_only_when_stalled` 新建独立用例。已有 100 bar 实测、106 bar 内部参考、120 bar 目标的输入可复用。前 14 拍不准恢复，第 15 拍有余量才恢复。用 `gain=1000/(50×0.95)`、上拍 200 rpm、上限 680 rpm 验证首拍只能逐步恢复。旧版直接输出 680 rpm，应在以下上界断言失败。测试同步检查 `Debug 6` 与状态一致。在 `fill_model_input` 后覆盖夹具默认值。先设置 `segment.targetPressure=120`、`segment.pressureKp=0.6`、`segment.pressureIntegralLimit=0.5`、`segment.maxFlow=input.outputMax=680/gain`、`input.flowToPumpSpeedGain=gain`、`input.kqBarPerSecRpm=2`、`input.systemGainBarPerRpm=3.8`。设置 `flowStep.valid/active/sawPush=true`、`target=120`、`preRequest=lastApplied=200/gain`、`admitted=hardCap=680/gain`，保留原测试的 15 拍循环及 Execute 调用，`gain` 在赋值前定义一次。

```c
const HYD_REAL gain = 1000.0f / (50.0f * 0.95f);
const HYD_REAL prevRpm = 200.0f;
const HYD_REAL maxRise = HYD_CLAMP_RECOVERY_RPM_S * 0.001f;
assert(state.pushActive && state.flowStep.recovering);
assert(output.outputFlow * gain <= prevRpm + maxRise + 1e-3f);
assert(output.outputFlow * gain < 680.0f);
assert(fabs(state.integralOutput) <= 0.50001f);
```

- [ ] **5.2 验证旧路径。** 运行 `cmake --build --preset unixgcc --target test_pressure_controller && ./out/build/unixgcc/test_pressure_controller`。保留未触发事件时原测试的满上限断言，不能替换掉它。额外覆盖连续计数被第 14 拍打断、首拍即需制动、交接后才提档和压力真正持续落后。
- [ ] **5.3 区分恢复与首次进入。** 保留原始 `参考−实测 > 5 bar`、`pushRate < 200 bar/s`、连续 15 拍及制动余量条件。对 `active` 事件触发的重新推进，不得由一次目标上调以外的上限写入伪造 `targetRaised`。恢复时清 `gap/trackLeft`，切到受限推进。每拍先判原始制动，再取以下上界。`Rrec` 对应 `HYD_CLAMP_RECOVERY_RPM_S`，与 Task 2 选定值一致。

```text
Q恢复前 = min(Qadmit, max(0, Qpre) + Rrec × 0.001 / G)   # 保护前推进请求
Q恢复后 = min(Qafter, Qadmit, max(0, Qlast) + Rrec × 0.001 / G)  # 仅约束正向，见 3.5
若仍在提档斜坡，同时服从 Rup 和 Rrec 两个上界
重新满足制动条件 -> 当拍退出推进，走 Task 4
达到当前 Qadmit 后保留恢复身份，直至交接或中止。降档当拍仍按 Task 3.5 取小
```

恢复时控制器 `outputFlow`、`feedbackFlow`、积分保持、饱和与调试量反映保护前请求，最终泵速及对外流量参考反映保护后请求，测试须同时读取两者。内部参考跟踪实测，诊断仍按原段目标判断，不能因参考贴住实测而误报达压。
- [ ] **5.4 约束恢复次数并退出。** 离线首轮分别试 1/2/3 次重新推进、累计恢复窗口 250/500/750 拍和连续稳定窗口 20/50 拍。计数仅在真正的恢复进入沿增加，持续时间从首次恢复起累计恢复中的拍数，二者均饱和计数。按 Task 2 验证后只保留一组选值。稳定确认分两步。曾实测 `P≥T` 后才置 `reached`，再要求目标不变、非推进、无卸压、内部参考已到目标、`abs(P−T)<0.5 bar`，与 [PressureHandle 的 INPRESSURE](../../../src/motion_interface.c#L2888) 同一严格带宽，连续满足窗口后才置 `settled`。失配重置连续计数。此判据与统计用 ±2 bar 调整时间分开。若 T=120 而 P=118.5 或 119.8 持续 100 拍且此前从未达压，不得锁定。已提档且稳定后只允许原 PI 调节，清上升与补偿，目标未变不得重新推进。未提档时只记录稳定历史，不能阻断旧逻辑。
- [ ] **5.5 验证预算耗尽与真实欠压。** 次数仅在下一次进入前检查，允许第 N 次完整执行并拒绝第 N+1 次。累计时长只数实际恢复输出的拍数，达到 M 拍后第 M+1 拍不再输出推进，若仍在恢复则转交 PI，沿用现有参考初始化与制动条件，禁止用重置预算原地重启。`exhausted` 禁止再推，正常 PI 可继续受限调节。用 N=1、M=3 的独立测试验证完整一次与严格三拍上限。未达压不能报成功。回归现有压力偏差诊断和工艺超时，特别检查 `PressureHandle` 为手动保压、`timeoutLimit=0` 的情形。若工艺未设置超时或欠压处理，应明确阻止现场放行，不假定库会自动停机。新目标或新命令可按原有条件重新开始，不能将所有再推进永久关闭。 原压力段不以普通运动超时兜底，实际欠压动作须结合工艺已配置的达压确认、欠压报警与失败退出逻辑验证。
- [ ] **5.6 逐项打断。** 提档期、交接期、恢复期分别注入降档、目标降低但仍高于 60 bar、目标回到 13 bar、目标 0、Stop、急停、Hold/Resume、失能、反馈故障、所有权抢占和重新启动。Stop 的 [早返回](../../../src/motion_control.c#L2715)在正常压力计算之前，必须显式清除新增过渡。不得把压力 Stop 改为卸压。故障、失能和新段通过原有清零路径复核，跨轴并发不共享计数。

- [ ] **5.6a 区分暂时卸压和退出命令。** 同票同目标下 `reliefActive` 可能由内部参考与实测偏差引起。进入时撤销正补偿及当前恢复，原有卸压优先，保留 `active/sawPush/reached/settled/exhausted`、已用次数与累计拍数，清连续稳定计数和重入等待。解除时重新锚定上升上界，连续等待须重新计满。用同一 120 bar 命令先超调、再欠压，检查已用预算不回满、稳定锁定不消失。 在 [UpdateReliefState](../../../src/pressure_controller.c#L1111) 刷新后、[推进输出早返回](../../../src/pressure_controller.c#L1250)之前再次检查当拍卸压状态，若生效则取消受限推进、正跟踪与本拍未实际执行的恢复计数，走原卸压处理。用单元输入构造“上拍未卸压、本拍已卸压且带恢复候选”并断言当拍不输出恢复流量。正常推进会把参考贴住实测，不能只凭压力骤降就认定该状态组合在整机发生。
- [ ] **5.6b Hold/Resume。** 暂停不计恢复时长。对已有事件且同票同目标的暂停，在 [Resume 重新 Prime](../../../src/motion_control.c#L2282) 前保存同目标历史与预算，成功后只恢复这些字段。清补偿、重入计数和恢复身份，以实际停留输出重接。不能把重新 Prime 导致的未锁存参考视作新目标而强制全流量，已完成或耗尽时阻止恢复，其他情况重新满足余量和等待条件。换票或目标变化则使用新命令规则。未发生提档的普通 Hold/Resume 逐拍不变。 **首拍取源覆盖 3.4。** [Hold 的安全输出](../../../src/state_reporter.c#L275)清公开泵速，`_lastCommandedFlow` 可能仍保留暂停前正值。只在活动事件同票恢复时关闭 Prime 的旧流量继承，避免旧 `targetFlow` 或反馈被选作正向跟踪种子。Prime 成功后将该次恢复的 `Qpre=Qlast=0`、`previousOutput=0`、`trackingRequested=false`，并显式让首拍取零覆盖缓存。按当前段重建 `target/rawCap/hardCap`，保留预算和锁定，置 `reconnect`。用暂停前 510 rpm、暂停输出 0、正向恢复夹具断言首拍 `0≤rpm≤Rup×0.001`，下一拍仍按步长增长，未误触发第二次提档。卸压需求优先，不用正向范围约束负值。

```bash
cmake --build --preset unixgcc
ctest --test-dir out/build/unixgcc -R 'test_pressure_(controller|push_closed_loop|stop_output|zero_dump|motion_feed|hold_diagnosis)|test_motion_interface_unit|test_stop_abort_takeover' --output-on-failure
```

- [ ] **5.7 审阅与提交。** 每个中止用例都检查本拍输出和下次命令首拍。建议提交 `feat: bound clamp pressure recovery and clear transient state on exit`。

### Task 6 · 新旧闭环对照、回归和现场验收

**文件** · `tests/test_pressure_push_closed_loop.c`、`tests/test_clamp_flow_step_sim.py`、`tests/test_motion_interface_unit.c`，新增本目录的 `2026-12-14-clamp-high-pressure-flow-step-results.md`。生产源码只在前面任务的失败用例要求时修订。

**接口** · 消费同一组波形、Task 1 的事件计数、Task 2 的指标以及 Task 3～5 的最终参数。每条结果必须含版本、参数、上限时序、负载、采样窗口、实测或模型标签。

- [ ] **6.1 先写组合断言。** 对相同的额定工况及两个提档时点各 10 个扰动对象，保存旧版、新版逐拍输出。旧版负载 +8% 时必须因恢复增量断言失败。用实际推进状态上升沿（排除高压首次进入）分别在新旧轨迹中按相同定义取提档当拍及之后的恢复索引，不能依赖只在新版存在的状态位。固定 30% 与固定 40% 为不改行为的对照，原固定 30% 未通过的 1049 ms 不得混作新策略达标。只有原始输入确实相同才比较逐拍输出。

```python
assert result["t100"] is not None and 0 <= result["t100"] <= 1000
assert result["peak"] <= 125.0 and 0 <= result["s2"] <= 100
assert len(result["events"]) == 0
assert result["ripple500"] is not None and legacy["ripple500"] is not None
assert result["t100"] <= legacy["t100"]
assert result["peak"] <= legacy["peak"] + eps_bar
assert result["s2"] <= legacy["s2"]
assert result["ripple500"] <= legacy["ripple500"] + eps_bar
rpm = result["rpm"]
idx = np.asarray(result["rejoin"], dtype=int)
assert np.all(idx >= step_ms) and np.all(idx > 0)
assert rpm[step_ms] <= max(0.0, rpm[step_ms-1]) + 170.0 / rise_ms + 1e-3
assert np.all(rpm[idx] <= np.maximum(0.0, rpm[idx-1]) + 170.0 / recovery_ms + 1e-3)
assert np.max(rpm - result["raw_cap_rpm"]) <= 1e-3
```

- [ ] **6.2 建立独立 C 验证。** 在现有 C 单节点对象中增加原始上限时序、可变负载、同段多次升降档。必须运行真实 `HYD_MotionControlFB_Cycle`，禁止用预先录制的 P 替代闭环对象。以相同的压力序列、上限和初始条件另做 Python/C 控制器逐拍比对，交接和恢复沿差异逐个解释。C 单节点与 Python 双节点的压力响应分开报告。若旧 C 对象未产生振荡，保留合成重入红灯及有振荡的双节点案例，禁止用无激励的绿灯代替验证。 同时报告同工况相对 `legacy` 的 t100、峰值、调整时间和纹波差。`eps_bar` 仅为同模型数值比较误差，初始使用 1e−6 bar（在执行 Task 2 前固定），禁止用它代替现场测量误差。合成恢复测试必须非空。若平滑导致任何配对工况变慢，明确标为未满足规格，在模型重选或回到设计评审，不能仅凭绝对上限通过。
- [ ] **6.3 检查兼容与资源。** 在仓库根目录执行以下命令。比较基线和修改后的测试名单，不能因条件注册减少而声称全面通过。若没有 matiec，注明 `test_hydaxis_segment_stopped_scans`、`test_hydaxis_real_core` 未运行，静态布局检查不能替代真实 PLC 编译。

```bash
cmake --preset unixgcc
cmake --build --preset unixgcc
ctest --test-dir out/build/unixgcc -N
ctest --test-dir out/build/unixgcc --output-on-failure
./out/build/unixgcc/test_fb_pool_budget
python3 -B tests/test_interface_layout_consistency.py
python3 -B tests/test_hydaxis_p0_contract.py
python3 -B tests/test_clamp_flow_step_metrics.py --recordings docs/data_deg/1214
python3 -B tests/test_clamp_flow_step_sim.py
git diff aa67060..HEAD --check
git diff --check
git diff --cached --check
git diff --exit-code aa67060..HEAD -- iec/ include/motion_interface.h pousHydMotion.xml
git diff --exit-code HEAD -- iec/ include/motion_interface.h pousHydMotion.xml
```

原有 `test_pressure_push_closed_loop` 的 3 个 Kq 工况仍需满足 900 ms、123 bar、100 ms 及高压前 10 拍达到上限的旧约束。检查 16 轴池大小、目标板 `.motionAlgoSection` 链接映射和 1 ms 周期最差执行时间。主机预算测试不能代替目标板测量。
- [ ] **6.4 现场复测前核查。** 仅在设备既有安全流程和调试许可下开展。保留模保与全部工艺限值。首轮复现长短按对应的真实档位变化，不强制修改按钮逻辑。记录机型几何、温度、负载、操作者动作时间和工艺阶段用于对齐，按钮信息不传入控制算法。
- [ ] **6.5 同步采集和判读。** 每 1 ms 采集 T、原始上限、泵目标与实际 rpm、电子尺位置、传感器压力与 FB 入口压力、Stop、保护动作。纹波阶次为 0 时采集 `Debug 0/1/2/3/4/6/7`，重点确认槽 6。可从测试跟踪或调试器补读 `pushRate`、`pushLagCount`、`Qadmit`、`gap`、积分、恢复预算及最终请求。不得更改现有槽位含义。槽 1 是参考斜率，不能代替 `pushRate`。点动记录目标转速乘 10，实际 rpm 直读。不同记录的实际转速和速度列倍率先校验。
- [ ] **6.6 逐项验收。** 同一条件新旧建议各至少 5 个周期，覆盖两个提档时点、不同负载和自动固定上限。配对前从旧版重复数据确定测量误差带，事后不得放宽。按下表记录中位数和最差值。

| 判据 | 通过条件 | 失败处理 |
|---|---|---|
| 往复及削流 | A、B 对应场景的历史型往复均为 0。复核最大单拍升降幅、局部压力峰谷和推进状态，排除仅降低平台躲过计数 | 标出首个分歧拍，回看每拍上限、参考、跟踪和恢复 |
| 达压效率 | 高压首拍至首次 P≥120 bar。实机和两种原阶跃各 10 个模型工况均 ≤1000 ms。20 个模型配对和配对实机均不得慢于对应旧版，A/B 的 953/974 ms 仅作现场基线，自动 818 ms 作对照 | 受限上升造成的时间损失必须显式列出，不能仅凭 ≤1000 ms 通过 |
| 超调和调整 | 从高压入口到 Stop 或卸压前，峰值 ≤125 bar。首次达压后最终进入 118～122 bar 并保持至高压结束用时 ≤100 ms。配对超调、调整时间不退化 | 超出基线重复误差即复查，不能只看 5 bar 宽限 |
| 保压纹波 | 同测点、同滤波，保压末完整 500 ms 峰峰值不劣于配对旧版。达压后窗口不足 500 ms 则不作通过判定 | 复核积分退饱和、跟踪残留及采样相位 |
| 保护与兼容 | 所有下降与保护路径及时生效，自动固定上限、无事件及范围外路径逐拍相同，无新报警和跨段残留 | 任一失败禁止上机放行 |

- [ ] **6.7 收尾。** 结果文件区分“实测旧版、旧版压力回放、新旧模型、真实 C 闭环、改后实机”。未获得设备证据时只报告离线结论。若出现保护滞后、压力异常、自动工艺退化、未达压或过期补偿，停止验证，按现场变更流程恢复经验证的旧库及原参数，保留失败波形和版本。建议提交 `test: verify clamp flow-step stability and compatibility`。

## 3. 执行前检查与审阅索引

| 规格条款 | 实施与证据 |
|---|---|
| §2～4 数据、回放和模型局限 | Task 1～2。实测重算、原版固定上限回放、提档前后时刻与 10 个扰动对象分开核对 |
| §5.1 上升受控 | Task 3。原始上限、有效上限与最终执行请求分离，降档不等待 |
| §5.2 交接与抗饱和 | Task 4。制动条件逐拍锁定，跟踪项有限，积分不替代补偿 |
| §5.3 受限恢复 | Task 5。恢复预算、保压状态、异常中断和新命令各自验证 |
| §5.4 来源识别修订 | 全局约束及 Task 3。工艺层负责按键，库内仅按已有信号判断事件，无新增点动标志 |
| §6 效率、超调、纹波、兼容性 | Task 6。真实控制器、模型和现场放行分开判定 |

执行前保留三项待验证的工程假设。第一，现场 105 几何是否与仓库写入值一致。第二，满足原制动余量的交接窗口能否提供有意义的流量跟踪。第三，第一轮模型参数能否同时达到抑振与配对效率要求。任何一项不成立均需记录反例并修订对应任务，不削弱原有保护，也不引入按钮来源标志。

## 4. 计划审阅记录（2026-12-14）

**审阅结论** · 方案 C 的六项实施任务已完成独立技术审阅与架构复审，修订后无剩余计划阻断项。工程验证从 Task 1 开始。以下结论仅适用于计划，未验证改进算法的实机效果。

| 首轮与复审提出的问题 | 纳入计划的修订 | 复核位置 |
|---|---|---|
| 来源不可见，直接压力命令也可能来自其他方向 | 仅用有效命令、已配置机构、HOLD 方向与段内上限变化。增加定向压力段负例 | §1.1、3.3～3.4 |
| 提档时可能已在 PI 阶段，参考上限又被锁存 | 保留同目标推进经历，在每拍正向轨迹上增加动态上界，不覆盖制动种子 | 2.1、3.4～3.5 |
| 持续降额可能递归压低请求，首拍降额仍可能残留正跟踪 | 分开保护前与保护后流量，首次降额在原限幅器前撤销正候选，保护状态每拍只推进一次 | 3.5a、4.4a |
| 提前锁定保压、卸压重置预算、暂停前缓存被重新使用 | 先达压再确认稳态，区分同目标调节和退出。恢复显式从零受限重接 | 5.4～5.6b |
| 历史压力计数无法识别模型中的大幅泵速恢复 | 同时检查压力事件和恢复沿增量，20 个动态模型工况逐对比较时间、超调与纹波 | §1、2.3、6.1～6.2 |
| 每轴状态可能超过现有宿主尺寸断言 | 保留两处宿主尺寸检查、16 轴池硬限制和目标板映射检查 | 3.5b、6.3 |

**审阅时的实证。** 从 `aa67060` 工作区在独立目录 `out/build/plan-review-1214` 重新构建。已注册的 77 项基线测试全部通过，现有编译器发出 6 条注释或未使用项警告。短枚举测试测得 52,992 / 64,512 B，宿主默认枚举 3,584 B/轴。当前环境未找到 `iec2c`，两项条件注册的 matiec 测试未执行。新构建的原版回放工具复现 10 对泵速边沿，A、B 平均绝对误差为 0.94、0.22 rpm。以上均为改动前的证据，不抵扣实施后的回归或现场验收。

