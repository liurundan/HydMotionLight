# FB_HydAxis 速度/压力段 Stop 停稳状态设计（bSegmentStopped 扩展）

2026-12-08 修订。代码基线 `08fbb47`。本文是 [2026-12-07 位置段停稳规格](2026-12-07-hydaxis-position-segment-stopped-design.md) 的扩展：把 `bSegmentStopped` 的语义从“位置段”扩展到“本实例启动的位置/速度/压力段被本实例的 Stop 停稳”。C 库、IEC 适配器和输出接口均不改。

## 1. 结论速览

| 问题 | 结论 |
|---|---|
| FB_HydAxis 如何获取“轴已停、本段已被 Stop 停止”？ | 现状只有 `fbStop.Done` + `fbHYD_ReadStatus.STATE = 6`，**`bSegmentStopped` 对速度/压力段永远不亮**。修复后复用 `bSegmentStopped`，不新增输出 |
| 是否需要判断当前轴实际速度？ | FB_HydAxis 层不需要再判：库内 Stop 完成判据已包含实测速度 `< 0.01 mm/s`。关油阀等不可逆动作仍需工艺层自己的实测零速确认 |
| `bStandStillOrAllowUpdate` 能否表达运动停止？ | 不能。它是“允许改参数/换段”的许可位，运行中恒 `TRUE`、空闲时也 `TRUE`，与停稳无关 |
| `bSegmentStopped` 能否用于判断停止、关闭油阀？ | 修复后可以作为“库级停稳完成 + 允许下发下段”的门控；物理零速确认仍由工艺层叠加 |

## 2. 背景

工艺层有两种停机需求：

1. 位置定位段（`HYD_MoveContinuousAbsolute`，含零终速和非零终速）在任意位置被 `bStop` 停止，然后继续下一段。该场景已由 2026-12-07 规格覆盖。
2. `HYD_MoveVelocity`（`CONTINUOUSUPDATE = TRUE`，运行中随时改目标）或 `HYD_PressureHandle` 在运动/建压过程中被 `bStop` 停止，工艺层需要一个与位置段同语义的“本段已被停止、可以下发下一条命令”的状态。

问题在于：速度/压力段没有 `COMMANDID` 输出，`bDone` 在运行期的语义是 `InVelocity`（速度误差 5%）/`INPRESSURE`（压力误差 0.5 bar），都不表达“段结束”。Stop 完成后 MoveVelocity/PressureHandle 只报 `COMMANDABORTED = TRUE`，而它只表示“命令被抢占”，在共享轴、外部 Stop、EStop 等场景无法区分“这是我自己的 Stop 停掉的”还是“被别的命令抢掉的”，也不携带停稳证据。

## 3. 执行链路（现状）

以下行号以基线 `08fbb47` 为准。

### 3.1 命令归属与编号

每个轴在 `motion_interface.c` 里有一个 `HYD_MotionControlFB` 实例，直接命令用 `_executionId` 编号、`_directOwnerTicket` 票、`_directOwnerKind` 种类仲裁（`include/motion_control.h:172-179`）：

| kind | 含义 |
|---|---|
| 0 | NONE |
| 1 | MOVE_ABSOLUTE |
| 2 | MOVE_CONTINUOUS_ABSOLUTE（位置段，有 `COMMANDID` 输出） |
| 3 | MOVE_VELOCITY |
| 4 | PRESSURE_HANDLE |
| 5 | STOP |

`HYD_ReadStatus.COMMANDID/COMMANDKIND` 通过 `HYD_MotionControlFB_GetDirectCommandId`（`src/motion_control.c:5254-5270`）报告：仅当 owner 非 NONE、票与当前执行编号一致、无故障，且 `FB_STATE ∈ {STARTING, RUNNING, HOLD, SEGMENT_COMPLETE, DONE}` 时返回编号。**Stop 完成后 `FB_STATE = DONE`，ReadStatus 仍报告这次 Stop 的编号和 kind 5**，直到下一条命令接管。这是整个停稳握手能够跨拍校验的基础。

### 3.2 Stop 接管

`HYD_RequestStopCommand`（`src/motion_control.c:4029`）在 `HYD_CMD_STOP` 分支（`motion_control.c:2431-2458`）里：

1. 记下被抢占命令的票（`HYD_RecordPreemptedDirectTicket`）；
2. `HYD_AdvanceExecutionId` 推进执行编号 → MoveVelocity/PressureHandle 下一次轮询即报 `COMMANDABORTED = TRUE, BUSY = FALSE`（`motion_interface.c:2626-2632`、`2845-2853`）。**这是被正常 Stop 抢占的表现，不是故障**；
3. 所有权切给 Stop：`_directOwnerKind = HYD_DIRECT_CMD_STOP`、`_directSessionState = HYD_DIRECT_SESSION_STOPPING`、`_isStopping = true`；
4. 记录 `_stopStartVel`：位置/速度段取 `STATE.plannedVelocity`；压力段取实测速度，实测值 `< 0.001` 时回退到规划速度。

### 3.3 减速

运行分支 `motion_control.c:3697-3716`：

- 速度段按 `startVel / t_dec` 线性把目标速度压到 0，并调用 `HYD_PrepareMotionStopRequest` 走正常规划/限幅路径；
- 压力段**只把减速斜坡作为完成门控**，不给速度设定，方向 HOLD，`lastTargetVelocity = 0`，压力诊断被抑制（`motion_control.c:2701`、`3176`、`3779`）。

减速度来自 `bStop.DECELERATION`（`uiDec`），库把有效时间归一到至少 100 ms。

### 3.4 完成判据与完成后的状态

`HYD_UpdateStopCompletion`（`motion_control.c:3488-3527`）：

```c
if (simulatedPressureStop ||
    (decelMag < HYD_THRESH_STOP_DECEL_DONE_MAG &&        /* 0.001 */
     fabs(fb->AXIS_REF.velocity) < HYD_THRESH_STOP_VEL_DONE_MAG)) {  /* 0.01 mm/s */
    ... _directSessionState = HYD_DIRECT_SESSION_DONE;
    HYD_ClearDirectPendingSlot(fb);
    HYD_SafetyStateManager_ApplyIdleState(fb, true, false);
    HYD_StateReporter_SetFbState(fb, HYD_FB_STATE_DONE);
}
```

`HYD_SafetyStateManager_ApplyIdleState`（`src/safety_state_manager.c:40-49`）→ `HYD_StateReporter_SetIdleState` → `ApplySafeOutputs`（`src/state_reporter.c:275-301`）：`PUMP_SPEED = 0`、`plannedVelocity/plannedFlow = 0`、方向 HOLD、`STATE.active = false`；状态置 FINISHED(6)。

`simulatedPressureStop`（`motion_control.c:3493-3495`）是仿真模式下压力段专用的旁路：**仿真里压力段 Stop 不检查实测速度**，实机上要检查。

超时看门狗：`5 × 理想减速时间 + 1 s`，自然下限 30 s（`include/hyd_config.h:375-381`），超时转 `HYD_DIAG_CODE_TIMEOUT` 故障保持。

### 3.5 Stop 之后各 FB 的输出

| 输出 | Stop 完成后 |
|---|---|
| `HYD_Stop.DONE` | TRUE（`motion_interface.c:1854-1856` 轮询 `_directSessionState == DONE`） |
| `HYD_Stop.COMMANDID` | 本次 Stop 自己的执行编号，Execute 保持高时稳定 |
| `HYD_MoveVelocity.BUSY/ACTIVE/INVELOCITY` | FALSE/FALSE/FALSE |
| `HYD_MoveVelocity.COMMANDABORTED` | TRUE（电平，直到 Execute 落沿） |
| `HYD_PressureHandle.BUSY/ACTIVE/INPRESSURE` | FALSE/FALSE/FALSE（`INPRESSURE` 可能因压力仍在而单独为 TRUE 的旧值不参与判定） |
| `HYD_PressureHandle.COMMANDABORTED` | TRUE（电平） |
| `HYD_ReadStatus.STATE` | 6 `HYD_STATUS_FINISHED` |
| `HYD_ReadStatus.COMMANDID / COMMANDKIND` | 本次 Stop 编号 / 5 |

### 3.6 Stop 立即 Done

`executeStop`（`motion_interface.c:1816-1819`）在首拍内部扫描后发现核心不在 STARTING/RUNNING/HOLD（即已完成、空闲或故障），直接 `DONE = TRUE`，不进入 Busy、不重新检测速度。这条路径不产生 STOP 编号，也不能作为“本次停稳”的证据。

## 4. 现状根因：bSegmentStopped 只覆盖位置段

`FB_HydAxis` 的“本段被我 Stop 停住”记录链是**只给位置段建的**：

- `bPositionOwned` 只在 `bMoveRising`（mode 1 上升沿）置位（`iec/FB_HydAxis.st:688-699`）；速度/压力段起步时 `udiPositionCommandID := 0`、`udiPositionStopID := 0`、`bPositionOwned := FALSE`；
- 200 步首拍 `bStopForPosition := bPositionOwned AND ...`（`FB_HydAxis.st:704`），速度/压力段恒 FALSE；
- 200 步 Done 分支只有 `bStopForPosition` 成立才置 `bStoppedLatched`（`FB_HydAxis.st:534-539`）；
- 发布条件 `bStoppedLatched AND bAxisOK AND bSegmentTicketCurrent AND (iAxisState = cAxisFinished)`（`FB_HydAxis.st:788-789`），`bStoppedLatched` 恒 FALSE → `bSegmentStopped` 恒 FALSE。

附带的不对称：位置段 Stop 带 `EXPECTEDCOMMANDID = 位置段编号` 守卫（`FB_HydAxis.st:707-714`），速度/压力段的 `udiPositionCommandID = 0` → `EXPECTEDCOMMANDID = 0`，即“停整轴”。这是既有契约，测试场景 14/15 按 `expectedStopGuard := 0` 断言（`PRG_HydAxisSegmentStoppedTest.st:241-243`）。

## 5. 候选输出评估

| 候选 | 定义 | 为什么不能用 |
|---|---|---|
| `bStandStillOrAllowUpdate` | `NOT bBusy OR (iStep = 100 OR 105)`（`FB_HydAxis.st:821`） | 运行中恒 TRUE（step 100），空闲、初始化、报警等待时也 TRUE；语义是“允许改参数/换段”，不是停稳 |
| `bDone` | 运行期映射 `InVelocity` / `INPRESSURE` | 停稳后 `InVelocity` 必然 FALSE；`INPRESSURE` 在保压时仍可能 TRUE。都不是段结束信号 |
| Move/Pressure 的 `COMMANDABORTED` | 命令被抢占 | 电平常亮，无法区分本实例 Stop、外部 Stop、其它 FB 抢占；不携带轴状态和停稳证据 |
| `fbStop.Done` | 本次 Stop 命令完成 | 只存在于 Stop 命令实例；Execute 落沿即消失；不能跨拍保持，且无票无法区分是谁的段 |
| **`bSegmentStopped`（复用）** | 本实例启动段被本实例 Stop 停稳 | 已有跨拍票模型、轴状态门控和确定性的保持/清除规则；位置段验证过。**选定** |

不新增输出变量：IEC 结构体增字段是 ABI 变更，收益为零；`bSegmentStopped` 的语义天然可以泛化为“本段被本实例 Stop 停稳”，位置段只是它的一个特例。

## 6. 实测速度：需不需要判断

- **命令完成判定**：不需要 FB_HydAxis 再判。Stop 完成判据本身已经包含实测速度 `< 0.01 mm/s`（`HYD_THRESH_STOP_VEL_DONE_MAG`），并在完成后强制泵速/流量/速度参考清零。`AXIS_REF.velocity` 来自 `stHydAxisRef.rActVelocity`（`FB_HydAxis.st:632-640`）。
- **关油阀**：`bSegmentStopped` 是“库级停稳”证据，不是“物理绝对静止”证据。液压保压、背压蠕动仍可能推着轴走，`docs/2026-12-02-mold-open-y6-shutoff.md` 的结论继续有效：关阀动作叠加伺服/实测零速确认。区别是：以前只能用 `bBusy` 拼，现在 `bSegmentStopped` 可以直接作门控位。

## 7. 设计：复用 bSegmentStopped

### 7.1 原则

1. 只改 `iec/FB_HydAxis.st`；C 库、适配器、接口结构体零改动。
2. 复用位置段已有的 `udiPositionStopID` / `bStopTicketCurrent` / `bSegmentTicketCurrent` / `bStoppedLatched` / 发布条件。
3. 位置段路径（`bStopForPosition`、零终速 `bStopRefreshTried`、`bNaturalComplete`）一字不动。
4. 不改变速度/压力段 Stop 的“整轴停止”语义（不加 `EXPECTEDCOMMANDID` 守卫），见 §9。

### 7.2 改动点

**改动 1：新增内部变量**（`FB_HydAxis.st` VAR 区，`bStopForPosition` 附近）：

```st
bStopForService : BOOL;
```

**改动 2：200 步首拍置位**（`FB_HydAxis.st:701-712`，与 `bStopForPosition` 同处）：

```st
IF bStopStarting THEN
    bStopForPosition := bPositionOwned AND NOT bStoppedLatched
        AND NOT fbMoveContAbs.CommandAborted AND NOT fbMoveContAbs.Error;
    bStopForService := ((uiActiveMode = 2) AND fbMoveVel.Busy AND NOT fbMoveVel.Error)
        OR ((uiActiveMode = 3) AND fbPresHdl.Busy AND NOT fbPresHdl.Error);
    udiStopExpectedID := udiPositionCommandID;
    IF udiPositionStopID <> 0 THEN
        udiStopExpectedID := udiPositionStopID;
    END_IF;
    bStopRefreshTried := FALSE;
END_IF;
```

`Busy` 证据同时排除了三种情况：空闲步 Stop（Move FB 已不 Busy）、段已被外部命令抢占（Move FB 报 `COMMANDABORTED` 且 Busy=FALSE）、EStop 路径。统一调用区里 Move FB 先于 Stop 轮询（`FB_HydAxis.st:664` 在 `701` 之前），所以 Stop 沿的当拍就能看到抢占。

**改动 3：Stop 票扩展**（`FB_HydAxis.st:715-717`）：

```st
IF bStopStarting AND (bStopForPosition OR bStopForService) AND fbStop.Busy THEN
    udiPositionStopID := fbStop.CommandID;
END_IF;
```

`udiStopExpectedID` 不改：服务段仍为 0，保持“停整轴”语义。

**改动 4：Done 分支 latch**（`FB_HydAxis.st:533-546`，位置 latch 之后、清归属之前）：

```st
IF bStopForService AND (iAxisState = cAxisFinished) AND bStopTicketCurrent
    AND (fbStop.CommandID = udiPositionStopID) THEN
    bStoppedLatched := TRUE;
END_IF;
bPositionOwned := FALSE;
bZeroEndOwned := FALSE;
bStopForPosition := FALSE;
bStopForService := FALSE;
```

**改动 5：清除点对齐**：

- `fbStop.CommandAborted` 退出分支（`FB_HydAxis.st:521-526`）清 `bStopForService`；
- 无效化块（`FB_HydAxis.st:775-779`）清 `bStopForService`。

`bMotionAccepted`（`FB_HydAxis.st:688-699`）已经清 `udiPositionStopID := 0`、`bStoppedLatched := FALSE`；新段被接受后 `bSegmentStopped` 自然落回 FALSE，无需新增清除。

### 7.3 发布条件保持原样

`FB_HydAxis.st:788-789` 不改：

```st
bSegmentStopped := bStoppedLatched AND bAxisOK AND bSegmentTicketCurrent AND (iAxisState = cAxisFinished)
    AND NOT bRestartPending AND ((iStep = 10) OR (iStep = 100));
```

服务段 Stop 后 `udiPositionStopID ≠ 0`，`bSegmentTicketCurrent`（`FB_HydAxis.st:763`）走 `bStopTicketCurrent` 分支：`ReadStatus.Valid AND kind = 5 AND COMMANDID = udiPositionStopID`。

### 7.4 扫描时序（速度段 Stop 成功）

| 扫描 | 事件 | 行为 |
|---|---|---|
| N | 运行中（iStep=100），`bStop` 上升沿 | CASE 置 iStep=200、`bCmdExecute=TRUE`；本拍统一调用区先轮询 MoveVelocity（Busy=TRUE）→ `bStopForService=TRUE`；Stop 接管，`fbStop.CommandID=K`，`udiPositionStopID=K`，`udiStopExpectedID=0` |
| N+1..M | 减速中 | MoveVelocity 报 `COMMANDABORTED`；`fbStop.Busy`；`ReadStatus` kind=5、id=K |
| M+1 | CASE 读上一拍 `fbStop.Done` + `ReadStatus=6` | `bStopTicketCurrent=TRUE`、`fbStop.CommandID=K` → `bStoppedLatched=TRUE`；清归属、`bCmdExecute=FALSE`、回 10 |
| M+1 | 同拍发布 | iStep=10 → `bSegmentStopped=TRUE`；统一调用区拉低 Move/Stop 的 Execute |
| 后续 | 下一条 `bStart` 被接受 | `bMotionAccepted` 清 `udiPositionStopID`/`bStoppedLatched` → `bSegmentStopped=FALSE` |

位置段的时序与之相同，只是 latch 走 `bStopForPosition` 分支。

### 7.5 保持与清除规则

- TRUE 保持到：下一次启动被接受、报警/故障、其它命令接管导致票失效、EStop、复位。
- 无效化块原有的“`bStoppedLatched` 为真但票不匹配 / 轴不是 FINISHED”条件同时覆盖服务段（`FB_HydAxis.st:773-774`），不需要新条件。
- 200 步内不发布；EStop 路径不 latch（步 300 → 报警 → 无效化清除）。

### 7.6 与位置段的隔离

- `bStopForService` 仅在 `uiActiveMode ∈ {2, 3}` 时为真；`bStopForPosition` 仅在 `bPositionOwned`（只由 mode 1 上升沿置位）时为真。两者互斥。
- 位置段的零终速特殊分支（`bStopRefreshTried`）和 `bNaturalComplete` 未改动。
- `udiPositionStopID` 是共享变量，但任何新段被接受时都会清零，位置/速度/压力三种模式一致。

## 8. PressureHandle 补充

复用 `bSegmentStopped`，不新建状态位。两个必须知道的边界：

1. **实机压力段 Stop 同样要过速度判据。** 若保压状态下轴持续蠕动，`Stop.Done` 不会到，最终 30 s 自然下限触发超时故障。这是安全行为，但工艺层要知道“压力没卸就 Stop”可能等很久。仿真里 `simulatedPressureStop` 会立即完成，**仿真通过不代表实机时序**。
2. **PressureHandle 的 `DONE` 只在 `SEGMENT_COMPLETED` 或整体 Done 时有效**（`motion_interface.c:2879-2883`）；被 Stop 抢占后走 `COMMANDABORTED` 分支，`DONE` 不会给。这正是需要 `bSegmentStopped` 的原因。

## 9. 共享轴：为什么服务段 Stop 不加 EXPECTEDCOMMANDID

位置段用 `EXPECTEDCOMMANDID = 本段编号` 防止“Stop 到达前轴已被别的命令接管，Stop 停掉了别人的段还报成功”。速度/压力段没有 `COMMANDID` 输出，要加守卫必须额外从 `ReadStatus` 锁存服务段编号，属行为变化：Stop 将从“停整轴”变成“只停本段”，共享轴上外部命令运行时会返回 `CommandAborted`。

本次不做，理由：

- 用户明确“不要过度设计”“尽量复用”，且要求与位置段修复不冲突；
- 现有 `bStop` 的语义是“停本实例所在轴”，工艺层用它急停时不应被守卫挡住；
- 误报风险已由 `bStopForService` 的 `Busy` 证据挡住大部分：外部抢占后 Move FB 报 `COMMANDABORTED` 且 Busy=FALSE → 不 latch。

残留窗口：Stop 沿当拍之后、Stop 内部扫描之前有命令插入（与位置段修复前的窗口同类）。可作后续可选增强。

## 10. 影响与风险

| 对象 | 影响 |
|---|---|
| 工艺层 | 速度/压力段 Stop 成功后 `bSegmentStopped` 变为 TRUE（此前恒 FALSE）。依赖 FALSE 的旧逻辑需检查；`bBusy`/`bDone`/`bPositionReached` 语义不变 |
| 共享轴 | 服务段 Stop 仍整轴；若另一 FB 实例正拥有轴，本实例 `bStop` 会停掉它，但不会报 `bSegmentStopped`（Busy 证据不成立）。行为与今天一致 |
| 仿真 | 压力段 Stop 立即完成、`bSegmentStopped` 立即置位；实机要等速度判据。验证时区分 |
| 测试资产 | 场景 14/15 的期望从 FALSE 变 TRUE；runner 场景数 44 → 47 |
| 维护 | 无 C 库改动；无 ABI 变更；位置段回归基线不变 |

风险：

- 实机压力段 Stop 可能 30 s 超时（保压蠕动）→ 这是库的保护行为，不是本次改动引入；
- `bSegmentStopped` 在 200 步不发布，工艺层若在 Stop 后同一扫描轮询，需要等下一拍；
- 外部命令接管后结果被清除（与位置段一致），工艺层应在确认后立即消费。

## 11. 测试计划

### 11.1 修改现有场景

`tests/iec/PRG_HydAxisSegmentStoppedTest.st`：

- 把 `stopOwnsPosition` 语义改为 `stopOwnsSegment`（变量可保留原名以减少 diff，但注释需更新）；
- 场景 14（速度段 Stop）、15（压力段 Stop）：`expectedStopped := TRUE`；`expectedStopGuard` 仍为 0；
- 场景 19（Move 已抢占 → Stop 不能归属）保持不变。

### 11.2 新增场景

| 场景 | 内容 | 期望 |
|---|---|---|
| 45 | 速度段运行中先被外部命令抢占（`fbMoveVel` 报 CommandAborted、Busy=FALSE），再按 `bStop` | Stop 照常执行（无守卫），但 `bSegmentStopped` 保持 FALSE |
| 46 | 速度段 Stop.Done 到达但 `ReadStatus.STATE ≠ 6` | 不 latch；结果 FALSE |
| 47 | 服务段 Stop 完成并发布 TRUE 后，其它 Stop 在轴上完成（`ReadStatus` 编号变为 9001/kind 5） | 保持被清除，`bSegmentStopped` 变 FALSE |

### 11.3 测试夹具

- `tests/iec/HydAxisScanStubs.st`：`HYD_MoveVelocity` / `HYD_PressureHandle` 增加外部量 `velBusy`、`velAborted`、`presBusy`、`presAborted`，替代当前 `Busy := Execute;`；
- `tests/iec/PRG_HydAxisSegmentStoppedTest.st` 每拍默认值里补 `velBusy := TRUE; velAborted := FALSE; presBusy := TRUE; presAborted := FALSE;`；
- `tests/iec/run_hydaxis_segment_stopped.py:16` 的 `SCENARIOS = range(1, 45)` 改为 `range(1, 48)`；
- PRG 初始化检查 `testScenario > 44` 改为 `> 47`，场景注释表补 45-47。

### 11.4 验收清单

1. 全部 47 个场景通过；
2. 场景 14/15：Stop.Done + STATE=6 后 `bSegmentStopped=TRUE`，下一条 Start 接受后 FALSE；
3. 场景 45/46/47：不得误报；
4. 位置段全部旧场景（含 19/24/38/39/41/43）行为不变；
5. `ctest` 全绿；`real_core` 联动脚本全绿。

## 12. 文档更新

- 本文新增；
- `docs/superpowers/specs/2026-12-07-hydaxis-position-segment-stopped-design.md`：§1 中“速度段、压力段的到达信号沿用各自语义”改为指向本文；原 case 7“速度或压力段 Stop 不能产生位置段成功结果”保留其“位置到达”含义，同时注明会产生 `bSegmentStopped`；
- `README.md:233-241`：把 handshake 说明从“位置段”改为“位置/速度/压力段”，注明 `bSegmentStopped` 的语义。

## 13. 验证步骤

```bash
cd ~/project/hdy-motion-light

# ST 逐扫描回归（需要 matiec 的 iec2c 与 gcc）
python3 tests/iec/run_hydaxis_segment_stopped.py

# C 库回归
cmake --build --preset unixgcc
ctest --test-dir out/build/unixgcc --output-on-failure

# 真实 ST + C 适配器联动
python3 tests/iec/real_core/run_hydaxis_real_core.py
```

实机验证点：

1. 速度段运动中 Stop → 泵速归零、`bSegmentStopped` 置位、下一条 Start 可接受；
2. 压力段 Stop 的实机停稳时间（关注保压蠕动导致的超时）；
3. 关油阀动作使用 `bSegmentStopped` + 伺服/实测零速双条件。

## 14. 明确不做 / 后续可选

- 不改 C 库、IEC 适配器、`motion_interface.h` 结构体；
- 不给速度/压力段 Stop 加 `EXPECTEDCOMMANDID` 守卫（§9，后续可选）；
- 不在 FB_HydAxis 内加实测速度二次判据；
- 不新增输出变量；
- 不改变位置段任何现有逻辑。

已知测试缺口（2026-12-08 实施时变异验证）：服务段 latch 的 `(fbStop.CommandID = udiPositionStopID)` 合取项没有独立场景。删掉该条件后场景 14/15/45/46/47 仍全部通过；它只防御“`udiPositionStopID` 残留旧编号而本次 Stop 未取得编号”的组合，需要构造两次 Stop 之间不接受新段的序列才能覆盖。

## 15. 代码导读（基线 08fbb47）

| 位置 | 内容 |
|---|---|
| `src/motion_control.c:2431-2458` | STOP 命令消费：抢占票、推进编号、切换 owner、记录 `_stopStartVel` |
| `src/motion_control.c:3697-3716` | 停止减速分支；压力段只做完成门控 |
| `src/motion_control.c:3488-3527` | Stop 完成判据（0.001 / 0.01 mm/s）与超时 |
| `src/motion_control.c:5254-5270` | `GetDirectCommandId`：DONE 状态仍保留编号 |
| `src/motion_interface.c:1774-1862` | `executeStop`：首拍扫描、守卫、立即 Done、Busy/Done 轮询 |
| `src/motion_interface.c:2497-2683` | `__mcl_cmd_MoveVelocity`：owner 路径、被抢占报 CommandAborted |
| `src/motion_interface.c:2726-2907` | `__mcl_cmd_PressureHandle`：同上 |
| `src/motion_interface.c:3183-3198` | `ReadStatus` 报告 COMMANDID/COMMANDKIND |
| `iec/FB_HydAxis.st:511-547` | 200 步：Done 分支与位置段 latch |
| `iec/FB_HydAxis.st:679-720` | 启动接受、Stop 调用、EXPECTEDCOMMANDID |
| `iec/FB_HydAxis.st:757-789` | 票校验与 `bSegmentStopped` 发布 |
| `iec/FB_HydAxis.st:821` | `bStandStillOrAllowUpdate` |
