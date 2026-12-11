# FB_HydAxis 上电空闲 Stop 确认实施计划

> 执行时可使用 `superpowers:executing-plans` 或 `superpowers:subagent-driven-development`，按复选框记录完成情况。

**目标**　首条普通 Stop 完成后，工艺层能在步 10 持续读到 `bSegmentStopped`，并用一个新的 Start 上升沿启动首个运动段。

**架构**　在现有步 200 消费立即完成的 Stop 回执，在扫描末以最新的轴状态决定能否对工艺层发布。用一个私有确认位与原有段停稳结果并联。

**技术栈**　IEC 61131-3 ST、matiec、Python 3、C99、CMake/CTest。实施前读取[上电空闲 Stop 规格](../specs/2026-12-11-hydaxis-idle-stop-ack-design.md)。

## 全局约束

- 生产改动集中在 `iec/FB_HydAxis.st`。增加私有状态 `bIdleStopAck : BOOL := FALSE` 和常量 `cAxisIdle : UINT := 0`，沿用公开引脚、步号和 Stop 适配器。
- 使用 `uiActiveMode = 0` 界定本实例尚未选中过运动模式。已有段的 `bStoppedLatched`、命令编号及 `FINISHED` 校验继续适用。
- 以扫描末最新的有效 IDLE 和命令编号 0 发布空闲确认。机械零速联锁由工艺动作使用有效反馈判定。
- 保留生产 ST 文件的 CRLF。以下命令在 WSL 仓库根目录执行。`MATIEC_IEC2C` 指向可执行的主机 `iec2c`，`MATIEC_LIB` 指向含 `ieclib.txt` 和 `C/iec_std_lib.h` 的目录。

## 任务 1　用逐扫描场景定义行为并修改轴封装

**文件**　[生产轴封装](../../../iec/FB_HydAxis.st) 和[逐扫描测试程序](../../../tests/iec/PRG_HydAxisSegmentStoppedTest.st)。复用场景 26（首条 Stop）和 11（首次 Start 与 Stop 同拍）、现有运动启动计数和失败码 7。

- [x] **改两处正向断言。** phase 10 继续断言步 200、Stop.Done 为 TRUE、编号 0、`expectedStopped = FALSE`。在只服务于 11/26 的 phase 55 增加 `expectedStopped := TRUE;`，更新其注释。共用的 phase 34/35 在原断言之后加上以下分支，复现真实空闲轴后续仍为 IDLE 的状态。

```iecst
IF (testScenario = 11) OR (testScenario = 26) THEN
    statusState := 0;
    expectedStopped := TRUE;
    IF testScenario = 26 THEN nextPhase := 111; ELSE nextPhase := 113; END_IF;
END_IF;
```

- [x] **在测试 CASE 中增加以下阶段。** 场景 26 检查状态失效、恢复、重新收 Stop 并确认；场景 11 在第二次消费 Done 当拍注入非零轴编号，仅改变编号以验证最新读数门控。两个场景最终都回到原 phase 36–38，验证新 Start 仅启动一次。夹具每拍默认 `expectedStopped := FALSE`、`statusValid := TRUE`。

```iecst
111:
    statusValid := FALSE;
    statusState := 0;
    expectedStep := 10;
    nextPhase := 112;

112:
    statusState := 0;
    axisCommandID := UDINT#0;
    axisCommandKind := 0;
    expectedStep := 10;
    IF testScenario = 26 THEN nextPhase := 113; ELSE nextPhase := 36; END_IF;

113:
    stopPulse := TRUE;
    stopDone := TRUE;
    statusState := 0;
    expectedStep := 200;
    checkStopPins := TRUE;
    expectedStopDone := TRUE;
    nextPhase := 114;

114:
    statusState := 0;
    expectedStep := 10;
    IF testScenario = 11 THEN
        axisCommandID := UDINT#9001;
        axisCommandKind := 2;
        nextPhase := 112;
    ELSE
        expectedStopped := TRUE;
        nextPhase := 36;
    END_IF;
```

- [x] **在原 ST 上跑红灯。** 两个场景应在 phase 55 报 `testFailure = 7`，确认失败来自缺少工艺确认。入口读取上面约定的两个 matiec 环境变量。

```bash
python3 tests/iec/run_hydaxis_segment_stopped.py --scenario 26
python3 tests/iec/run_hydaxis_segment_stopped.py --scenario 11
```

- [x] **记录本次空闲回执。** 在 FB 的 `VAR CONSTANT` 加入 `cAxisIdle : UINT := 0;`，在私有 `VAR` 加入 `bIdleStopAck : BOOL := FALSE;`。以下赋值放在步 200 的 `ELSIF fbStop.Done AND fbHYD_ReadStatus.Valid THEN` 内、原位置段判定之前。错误、故障及抢占分支已有更高优先级。

```iecst
bIdleStopAck := (uiActiveMode = 0) AND (iAxisState = cAxisIdle)
    AND (fbStop.CommandID = 0) AND (fbHYD_ReadStatus.COMMANDID = 0);
```

- [x] **用本拍反馈发布并清除。** 在 `bNaturalComplete` 处理后，将原 `bSegmentStopped` 赋值替换为下面两条。第一条撤销已失效的空闲确认，第二条保留原运动段表达式。

```iecst
bIdleStopAck := bIdleStopAck AND (iStep = 10) AND bAxisOK
    AND (iAxisState = cAxisIdle) AND (fbHYD_ReadStatus.COMMANDID = 0);
bSegmentStopped := bIdleStopAck OR (bStoppedLatched AND bAxisOK AND bSegmentTicketCurrent
    AND (iAxisState = cAxisFinished) AND NOT bRestartPending AND ((iStep = 10) OR (iStep = 100)));
```

- [x] **跑绿灯。** 重跑上面两个定向场景，再运行以下命令。预期 47 个场景全部通过，公开接口与命令归属源码契约通过。重点查看 14/15（速度与压力段）、16/18/33/34（故障与急停）、38/39/41（共享轴抢占）。

```bash
python3 tests/iec/run_hydaxis_segment_stopped.py
python3 tests/test_hydaxis_p0_contract.py
```

## 任务 2　将首条 Stop 加入真实 ST/C 联调回归

**文件**　[联调驱动](../../../tests/iec/real_core/hydaxis_real_core_main.c) 和[联调运行入口](../../../tests/iec/real_core/run_hydaxis_real_core.py)。复用直压轴仿真、生产 ST、XML 适配器、现有 `scan()` 和 `start_segment()`。

- [x] **增加 `idle-stop` 场景。** 在驱动的 `main` 前增加以下函数。`scan()` 每拍调用 FB，并在返回前撤销外部命令脉冲。扫描末分别检查控制器回执、工艺输出和第一次运动的启动计数。

```c
static bool run_idle_stop(void)
{
    if (!scan()) return false;
    REQUIRE(REF.ISTEP == AXIS_READY && V(STATUS.VALID) && V(STATUS.STATE) == 0 &&
            !V(AX.BSEGMENTSTOPPED), "expected idle axis before the first Stop");

    V(program.STOPCOMMAND) = true;
    if (!scan()) return false;
    REQUIRE(REF.ISTEP == 200 && V(STOP.DONE) && !V(STOP.BUSY) &&
            V(STOP.COMMANDID) == 0 && V(STATUS.COMMANDID) == 0 &&
            !V(AX.BSEGMENTSTOPPED), "expected immediate Done before publication");

    if (!scan()) return false;
    REQUIRE(REF.ISTEP == AXIS_READY && !V(STOP.EXECUTE) && !V(STOP.DONE) &&
            V(STATUS.VALID) && V(STATUS.STATE) == 0 && V(STATUS.COMMANDID) == 0 &&
            V(AX.BSEGMENTSTOPPED), "missing idle Stop acknowledgement");
    if (!scan()) return false;
    REQUIRE(V(AX.BSEGMENTSTOPPED) && move_edges == 0, "lost the idle acknowledgement");

    start_segment(8000u, 200u);
    if (!scan()) return false;
    REQUIRE(V(MOVE.BUSY) && move_edges == 1 && !V(AX.BSEGMENTSTOPPED),
            "first Move did not consume the idle acknowledgement");
    if (!scan()) return false;
    REQUIRE(move_edges == 1 && !V(AX.BSEGMENTSTOPPED), "unexpected second Move edge");
    return true;
}
```

- [x] **接入现有运行入口。** 在 `main` 的场景选择链追加 `else if (strcmp(scenario, "idle-stop") == 0) { passed = run_idle_stop(); }`。Python 的用例元组改为 `("natural", "stop", "race-low", "race-busy", "idle-stop")`。复用 CMake 已注册的两个 IEC 测试。

- [x] **验证联调和全套回归。** 配置主机 matiec 并构建。先用 `ctest -N` 核对下列三个测试均已注册，再执行定向和全套 CTest。联调入口须完成 `idle-stop`、自然定位、主动 Stop 和两个共享轴抢占场景。

```bash
cmake --preset unixgcc -DMATIEC_IEC2C="$MATIEC_IEC2C" -DMATIEC_LIB="$MATIEC_LIB"
cmake --build --preset unixgcc
ctest --test-dir out/build/unixgcc -N -R 'test_hydaxis_(p0_contract|segment_stopped_scans|real_core)$'
ctest --test-dir out/build/unixgcc --output-on-failure -R 'test_hydaxis_(p0_contract|segment_stopped_scans|real_core)$'
ctest --test-dir out/build/unixgcc --output-on-failure
```

交付时记录两个定向场景的红灯和绿灯、47 个逐扫描场景、5 个真实 ST/C 场景及全套 CTest 的结果。按仓库约定将生产修改与回归用例作为一项行为变更提交，建议提交主题为 `确认轴上电后的首条空闲 Stop`。

**文档阶段试跑**　将计划中的代码片段应用到临时副本后，场景 26 和 11 在原 ST 的第 3 次扫描均触发断言 7。应用轴层改动后，47 个逐扫描场景和 5 个真实 ST/C 场景全部通过。

## 正式实施与验证记录

2026-12-11 在当前工作区完成实施。更新期望后，原 ST 在场景 26、11 的第 3 次扫描均触发断言 7；真实联调的第三次扫描（编号 2）也因回到步 10 时缺少确认而失败。修改后，场景 26 和 11 分别通过 11 拍、10 拍，47 个逐扫描场景、9 项源码契约检查和 5 个真实 ST/C 场景全部通过。当前工作区重新构建后，3 项定向 CTest 和完整的 79 项 CTest 均通过。
