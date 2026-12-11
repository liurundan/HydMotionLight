# 压力模式 Stop 当拍撤销泵请求实施计划

> 执行时可使用 `superpowers:executing-plans` 按任务推进。复选框表示实际进度。

**目标**　在 1 ms 控制周期内，压力段接受 Stop 的当拍，本轴目标泵速和流量归零。覆盖正向保压、反转卸压和卸压已经结束的情况。

**设计**　按 Stop 接管前的活动段 `mode` 选择停车方式。压力段立即撤销执行器请求，停止会话继续处理反馈、完成条件和故障。位置段和速度段继续使用运动减速路径。

**技术栈**　C99 核心、IEC 功能块、CMake `unixgcc`、CTest。需求依据为 2026-12-02 已确认的顶针 Stop 分析。以下约定足以独立实施。

## 控制与接口约定

| 接管前的活动段 | Stop 接受当拍 | 等待与完成 |
|---|---|---|
| 压力闭环，包括 `PressureHandle` 和配方压力段 | 本轴泵速、流量及参考为零 | 实机继续执行原有停稳判定与 Stop 看门狗，期间保持零请求。仿真压力段继续按已有约定完成。 |
| 位置段，包括 `MoveContinuousAbsolute` 接近目标阶段 | 锁存上一拍规划速度并按减速时间停车 | 保留限压、软限位、实测停稳和诊断。位置段触发限压时也按位置停车。 |
| 速度段，包括 `MoveVelocity` 和连续位置运动的末速度维持阶段 | 锁存上一拍规划速度并按减速时间停车 | 继续使用速度段的完成条件。 |
| 多轴共泵 | 被停止的压力轴撤销自己的请求 | `GetPumpRequest` 对其他活动轴继续仲裁。单轴时总请求为零。 |

归零点定义为 **Stop 上升沿对应的 `__mcl_cmd_Stop` 调用返回时**，同拍读取泵请求就应得到新值。验收使用目标 rpm 和 L/min。实际泵速与压力用于观察执行器响应，`Stop.DONE` 用于工艺时序。保压工况指正在执行的压力闭环段，PLC 的 `HYD_Hold` 暂停命令有独立语义。

## 已取得的基线

当前基线为 `c56418d`。12 月 2 日三次顶进、三次顶退的卸压结束沿，全部在同一采样点出现由负转正的泵请求，100 ms 后归零。第一次顶进在 3655 ms 从 −272 跳到 +631.58 rpm，在 3752 ms 达到 96.18 bar。11 月 27 日切阀振动曲线在 2320 ms 看到 Y7、Y10 输出均为零，2321 ms 目标从 −125.63 跳到 +631.58 rpm。该文件仅能用工艺事件对齐，没有 Stop 通道。[12 月 2 日 CSV](../../data_deg/bug/vofa_waveform_20261202_101144_489.csv) · [11 月 27 日 CSV](../../data_deg/bug/vofa_waveform_20261127_152653_644.csv)

离线夹具使用真实 IEC 入口和非仿真轴。泵排量 50 mL/rev、容积效率 0.95、最高转速 1700 rpm、压力段流量百分比 30%、控制器 RBFPID。试验用两腔面积 5000 mm² 和输入轴速度为构造条件。正向保压用例设定与反馈均为 55 bar，通过 `INPRESSURE` 确认到压，并设置非零保压流量。CSV 转速单位是 10 rpm/计数，下表已经换成 rpm。

| 新测试工况 | Stop 前本轴 rpm | Stop 当拍实测 | 修复验收 |
|---|---:|---|---|
| 反转卸压，轴速度 +150 / −150 mm/s | −272.00 | 两种方向均为 +631.58 rpm | 本轴和单轴总请求均为 0 |
| 反转卸压，轴速度为零 | −272.00 | 外部请求为 0，`_lastCommandedFlow` 残留 −12.92 L/min | 输出和上拍执行流量记录均为 0 |
| 正向保压，轴速度 +75 mm/s | +73.68 | +473.68 rpm | 本轴和单轴总请求均为 0 |
| 卸压完成，轴速度 +75 mm/s | 0 | +473.68 rpm | 继续为 0 |
| 卸压完成，轴静止 | 0 | 0，握手正常 | 保留该结果 |
| 顶针卸压，另一个轴正向保压 | −272.00 | 总请求 +631.58 rpm | 顶针为 0，总请求取另一个轴的 +73.68 rpm |

## 任务一　建立可重跑的回归基线

- [x] 在 [test_pressure_stop_output.c](../../../tests/test_pressure_stop_output.c) 建立七个工况，通过 `SetAxisFeedback → PressureHandle → Stop → GetPumpRequest` 采集输出。持续调用旧压力 FB，验证抢占后的 `COMMANDABORTED`。非零速度工况分别在 Stop 后 20 ms 或 120 ms 停稳，逐拍检查到 140 ms。
- [x] 在 [CMakeLists.txt](../../../CMakeLists.txt) 将 `test_pressure_stop_output` 链接到 `HydroMotionLib` 并注册 CTest。
- [x] 以修复前的生产源码验证。原有 65 项通过，新 CTest 内六个工况在 Stop 当拍失败，一个静止对照通过。每个失败工况打印实际轴请求、仲裁请求和流量。

在仓库根目录的 WSL shell 重跑准备阶段检查。最后一条在修复前应返回非零，输出与上表对应。

```sh
cmake --preset unixgcc -B out/build/pressure-stop-prep
cmake --build out/build/pressure-stop-prep --parallel 6
ctest --test-dir out/build/pressure-stop-prep --output-on-failure -E '^test_pressure_stop_output$'
ctest --test-dir out/build/pressure-stop-prep --output-on-failure -R '^test_pressure_stop_output$'
```

## 任务二　让压力 Stop 发布零请求并保留完成时序

产品修改集中在 [motion_control.c](../../../src/motion_control.c)。入口和握手参考 [motion_interface.c](../../../src/motion_interface.c)，状态清理参考 [state_reporter.c](../../../src/state_reporter.c) 与 [safety_state_manager.c](../../../src/safety_state_manager.c)。

- [x] 在 `HYD_MotionControlFB_RunRunningState` 的活动段、传感器、时间戳和配置校验之后，以这个条件分流。进入 `HYD_ExecuteActiveSegmentControl` 后复用已清零的输出结构，在执行压力斜坡或控制器前返回零请求。判据取核心的活动段，PLC 在 Stop 同拍可能已经将调试模式清零。

```c
const HYD_BOOL pressureStopping =
    fb->_isStopping && segment->mode == HYD_MODE_PRESSURE_CLOSED_LOOP;
```

- [x] 压力 Stop 当拍和后续等待拍都跳过压力参考生成、零压卸压、RBFPID 运算及 `HYD_MotionControlFB_MapTemplateVelocity`。利用 `HYD_StateReporter_ReportExecution` 的零规划输出、零泵输出、`HYD_DIRECTION_HOLD` 和 `HYD_PRESSURE_CONTROLLER_NONE` 发布状态。同步 `_lastCommandedFlow`、规划历史和仿真执行参考，避免下次接管继承旧流量。等待期间维持正在执行的 Stop 会话，只有满足完成条件后才调用 `HYD_SafetyStateManager_ApplyIdleState`。
- [x] 保留每拍的反馈时间戳更新、实际压力上限及已配置的位置保护。撤销压力目标后，跟踪误差诊断应停止比较旧保压设定。固定压力上限继续按实际压力判断。保护触发时先记录故障并撤销输出，随后由 Stop FB 返回错误。避免一个提前返回同时跳过所有诊断。
- [x] 原 `HYD_RunRunningStateStopping` 中的速度映射和停稳判定已拆为 `HYD_PrepareMotionStopRequest` 与 `HYD_UpdateStopCompletion`。实机沿用现有的两项完成条件和超时规则。原减速剩余量可仅用于保持完成时序，不能再用于计算压力段执行器指令。仿真压力段保留已有完成时序。位置、速度段沿用现有速度映射和带保护的限幅入口。

```c
/* Existing hardware completion condition. */
decelMag < HYD_THRESH_STOP_DECEL_DONE_MAG &&
    fabs(fb->AXIS_REF.velocity) < HYD_THRESH_STOP_VEL_DONE_MAG
```

- [x] 运行任务一的定向 CTest。通过条件为七个工况均成功。对于运动反馈持续非零的工况，输出当拍为零，`BUSY` 持续到反馈停稳，旧压力 FB 失去所有权。完成后，轴泵速、`STATE.commandedPumpSpeed`、`STATE.plannedFlow`、`STATE.references.flowReference` 和 `_lastCommandedFlow` 均为零。

## 任务三　验证模式隔离、故障和下一次动作

- [x] 在 `tests/test_pressure_stop_output.c` 补两个压力轴时序。第一组在 Stop 等待中把实际压力从 0 升到 18.8 bar，逐拍断言泵请求仍为零。待 `DONE` 后先撤销两个 FB 的 `EXECUTE`，再用新的 `PressureHandle` 上升沿启动正向保压，验证新持有者能正常供油。第二组从 `MoveContinuousAbsolute` 切到 `PressureHandle(PRESSURE=0)`，确认负泵速后发 Stop，验证同拍归零。再经 `LoadRecipe/StartSegment` 对 `HYD_MODE_PRESSURE_CLOSED_LOOP` 配方段重复归零断言。
- [x] 用 [test_stop_diagnostics_retained.c](../../../tests/test_stop_diagnostics_retained.c) 的核心入口覆盖压力 Stop 等待中的时间戳回退、速度反馈 NaN、持续不落入停稳区。时间倒退用直接 `HYD_MotionControlFB_Cycle` 注入，IEC `Publish` 会重写实机时间戳。期望故障码分别为 `HYD_DIAG_CODE_TIMESTAMP_ROLLBACK`、`HYD_DIAG_CODE_SENSOR_FAULT`、`HYD_DIAG_CODE_TIMEOUT`，泵请求始终为零。另在有效位置窗口内保持实压超过配置上限及容差，超过现有去抖和升级时间后核对原压力上限故障。
- [x] 依次验证位置接近段、末速度维持段、直接速度段、运动限压生效时的 Stop。四组都从非零规划速度发 Stop，比较入口模式、首拍和后续规划速度、实际限幅后的流量以及 `DONE`。外部 Stop 不得绕过原减速和运动保护。已有测试通过后，对没有覆盖到的“限压与 Stop 同拍”组合，在相应的运动集成测试补上断言。
- [x] 在 `unixgcc` 构建中先跑下列定向集，再跑全套。合入证据包括完整 CTest 返回零及新增压力 Stop 输出。所有测试在 Debug 构建中启用断言。

```sh
cmake --build out/build/pressure-stop-prep --parallel 6
ctest --test-dir out/build/pressure-stop-prep --output-on-failure -R 'pressure_stop_output|stop_immediate_done|stop_diagnostics_retained|moveabsolute_stop_integration|movecontinuousabsolute_integration|movevelocity_stop_reverse_restart|motion_interface_unit|motion_interface_negative_speed|pressure_zero_dump|mold_protect'
ctest --test-dir out/build/pressure-stop-prep --output-on-failure
```

## 离线验收记录（2026-12-02）

| 验证 | 结果 |
|---|---|
| 单轴及共泵 | 七个非仿真基线工况均通过。Stop 当拍本轴目标为 0 rpm、流量为 0 L/min。独立保压轴仍请求 +73.68 rpm。 |
| 等待与重启 | 退向反馈在 20 ms 提前停稳，仍遵守原 100 ms 完成条件。持续运动至 120 ms 时保持 BUSY 和零请求。压力由 0 回升到 18.8 bar 时维持零请求，新的启动沿可重新供油。 |
| 工艺调用链 | 连续位置运动被卸压接管后，负泵速在 Stop 接受拍归零。随后注入无效速度反馈，PLC Stop 报传感器故障且泵请求仍为零。 |
| 配方压力段 | 时间倒退、速度反馈 NaN、停稳超时、压力上限和软限位升级均进入预期故障并保留快照。压力段的 100 ms Stop 使用原有 30 s 自然停稳超时下限。 |
| 运动段隔离 | 连续位置接近段和末速度维持段在 Stop 后 50 ms 仍按规划减速并供油。速度段限压生效时规划速度继续衰减，限幅后的泵速保持零，随后正常 DONE。 |
| 构建及自动化 | WSL `unixgcc` Debug 构建成功，定向 CTest 10/10，全套 CTest 66/66。GCC `-fanalyzer -Wall -Wextra` 检查核心文件仅报告原有的 `HYD_ReportCommandNotAllowed` 参数 `state` 未使用。 |

## 设备验收（待上机采集）

按原工艺各采一组 1 ms 曲线，包括三次顶进顶退和压力模式切阀振动。同步记录 `bStop`、Stop 的 `BUSY/DONE`、顶针轴有效模式、顶针电子尺及其速度、两路阀输出、顶针轴泵请求、总泵请求、实际伺服转速和压力。以 Stop 接受拍对齐，检查当拍至下一合法启动期间本轴请求持续为 0 rpm。其他轴有请求时单独核对仲裁。比较提前关阀场景的实压峰值和实际伺服响应，记录反馈停稳与 `DONE` 的时刻。上机数据是最终工艺验收项，离线测试只验证软件请求与握手。
