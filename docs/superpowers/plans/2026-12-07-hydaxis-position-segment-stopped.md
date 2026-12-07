# FB_HydAxis 位置段停稳与下一段启动修改计划

> 执行时使用 `superpowers:executing-plans` 逐项实施，也可由 `superpowers:subagent-driven-development` 按任务实施并评审。以下复选框用于记录实施进度。

**目标**　工艺层通过 `bSegmentStopped` 等待本次位置段主动停车或零终速自然完成，再用一个新上升沿启动下一段。

**架构**　由 `FB_HydAxis` 仲裁 Start、Stop 和待发换段，按底层 FB 实际接受的命令记录本段归属。C 层负责规划、测量速度和判定完成，IEC 层负责在可以受理下一条命令时发布结果。

**技术栈**　IEC 61131-3 ST、项目液压运动 C99 库、CMake/CTest、Python unittest、目标 PLC 或兼容仿真器。

**规格**　实施前读取提交 `e5b4f2c` 中的[位置段停稳规格](../specs/2026-12-07-hydaxis-position-segment-stopped-design.md)。

## 实施与验证记录

生产 ST 提交为 `d9e68f8`。使用 matiec 0.1 编译生产扫描逻辑、脚本化底层回执执行 36 个场景，并用单入口配置复测第 20 个场景，合计 37 轮、425 次扫描。启用该测试后，unixgcc 的 73 项 CTest 全部通过。另一组离线联调使用 PLCopen XML 的实际 C 调用、项目的 HydroMotionLib 和内置直压轴仿真；20 mm 零终速自然定位和 80 mm 非零终速段途中 Stop 后的下一段分别只产生一个 Execute 上升沿。

在 WSL 中将 `MATIEC_IEC2C` 设为主机 iec2c 的绝对路径，`MATIEC_LIB` 设为同时包含 `ieclib.txt` 和 `C/iec_std_lib.h` 的目录。用下列命令注册逐扫描回归并生成可读的 CSV。没有 matiec 时，默认 CTest 仍运行 C 库和 ST 源码契约测试。

```bash
cmake --preset unixgcc -DMATIEC_IEC2C="$MATIEC_IEC2C" -DMATIEC_LIB="$MATIEC_LIB"
cmake --build --preset unixgcc
ctest --test-dir out/build/unixgcc --output-on-failure
python3 tests/iec/run_hydaxis_segment_stopped.py --iec2c "$MATIEC_IEC2C" --matiec-lib "$MATIEC_LIB" --trace out/hydaxis_segment_stopped_scans.csv
```

**共享轴归属仍待解决。** 两个反例均用真实 HydroMotionLib 复现。在同模式 Execute 低拍后，外部 Move 在第 29 扫描接管，本地 Stop 停掉外部 Move，封装在第 181 扫描误报本段停稳。在另一轮中，本地 Stop 的编号是 2，外部 Move 接管后它仍保持 Busy。第 53 扫描另一实例发出编号 5 的 Stop，本地封装在第 155 扫描把编号 5 的完成归给了编号 2。现有 C 适配器只核对当前命令种类为 Stop。如果没有后续 Stop，本实例也可能一直等待。单命令源路径已通过验收，多命令源还需补上原位置段及本次 Stop 的命令身份核对。复现记录位于工作树的 `out/verification/hydaxis-segment-stopped/real-core/race-low.csv` 和 `race-busy.csv`。

## 全局约束

- 在 `FB_HydAxis.VAR_OUTPUT` 末尾追加 `bSegmentStopped : BOOL`，初值 FALSE。保留现有工艺输入、`bBusy`、`bDone`、`bPositionReached` 和 `bStandStillOrAllowUpdate` 的调用契约。
- 零终速分类使用本段实际下发的终速幅值 ≤ 0.001 mm/s。自然定位容差、主动 Stop 的指令阈值 < 0.001 mm/s 和实测阈值 < 0.01 mm/s 继续由 C 库执行。IEC 层无需复制速度比较或增加停车定时器。
- 同模式换段保留一个底层 Execute 低扫描。停止期间和消费 Stop.Done 的扫描不缓存 Start。首次上电空闲不能产生已完成段的结果。
- 输出 TRUE 同时要求有本段完成证据、轴状态有效无故障、当前扫描结束后可接受新启动。所有需要重启的用例均验证下一条底层 Execute 恰好出现一个上升沿。

## 文件与验证入口

| 文件 | 实施用途 |
|---|---|
| [iec/FB_HydAxis.st](../../../iec/FB_HydAxis.st) | 修改第 93 行附近的输出与私有状态、第 319 行起的边沿与参数映射、第 463 行起的状态机、第 564 行起的底层调用及第 624 行起的输出汇总。保持现有文件的 CRLF。 |
| [tests/test_hydaxis_p0_contract.py](../../../tests/test_hydaxis_p0_contract.py) | 增加公开接口与关键连接的源码契约断言，沿用现有 CTest 注册。 |
| `tests/iec/PRG_HydAxisSegmentStoppedTest.st`（新增） | 目标 PLC 仿真的逐扫描测试程序，直接实例化生产 `FB_HydAxis`。提供用例号、扫描计数、阶段和首个失败编号，以便逐拍调试。 |
| [tests/test_movecontinuousabsolute_integration.c](../../../tests/test_movecontinuousabsolute_integration.c) | 复用手动反馈、连续定位和 Stop 用例，在现有夹具中补上未覆盖的双阈值及首拍完成顺序。使用已注册的可执行文件。 |
| [src/motion_interface.c](../../../src/motion_interface.c)、[src/motion_control.c](../../../src/motion_control.c)、[src/motion_planner.c](../../../src/motion_planner.c)、[src/segment_completion.c](../../../src/segment_completion.c) | 核对命令接受、完成归属、停车与阈值行为。生产改动集中在 IEC 封装。 |

下列 shell 命令从 WSL 仓库根目录运行。基线的 6 项定向 CTest 已通过。仓库内记录的 PLC demo 是历史生成代码。它的 `FB_HYDAXIS1/2/3` 不能代替这次修改的 ST。当前环境的 PATH 未找到 `iec2c`、`iec2iec` 或 Beremiz 命令，且生产 ST 含 `METHOD PUBLIC`。动态测试使用支持该方言的工程运行时。将 `ST_HydAxisRef.st`、`FB_HydAxis.st`、测试程序以及项目的 HYD 功能块导入同一个仿真工程。

## 任务 1　先修复 Stop 与换段的仲裁

**文件**　`iec/FB_HydAxis.st`，新建 `tests/iec/PRG_HydAxisSegmentStoppedTest.st`。

**接口**　输入是扫描入口步号、`rTrigStart.Q`、`rTrigStop.Q`、`rTrigEStop.Q` 及上一拍实际使能的运动模式。产生本扫描发给定位、速度、压力三个 FB 的 Execute 和待发同模式换段状态。覆盖规格用例 5、8。

- [ ] **先跑失败用例。** 在 1 ms 仿真任务中每拍调用轴实例一次。先以 `uiMode=1`、`uiEndSpd>0` 启动长行程位置段。等定位块 Busy 后分别注入表中输入。每个场景重新初始化或正常结束后再启动。先用旧 ST 重现 105 丢沿和异模式 Start+Stop 同拍错误启动。

| 扫描入口与刺激 | 本扫描必须观测到 |
|---|---|
| 10，同时 Start 和 Stop | Stop.Execute 高，三个运动 Execute 都没有上升沿 |
| 100，位置段运行，Start 请求新位置段或速度段，同时 Stop | 旧活动模式没有被改写，新段没有上升沿，Stop.Execute 高 |
| 100 请求同模式换段，下一扫描入口 105 发单拍 Stop | 转入 200，待发段取消 |
| 105 无 Stop，低扫描结束。随后入口 100 发单拍 Stop | Stop.Execute 高，运动 Execute 保持低。停车后没有补发沿 |
| 同模式换段全程无 Stop | 实际运动 Execute 呈高、低、高，最后一拍恰好一次新沿 |

测试程序在每次调用 DUT 前保存 `stHydAxisRef.iStep`，调用后记录出口步号与各 FB 引脚。在仿真监视或测试绑定中使用实际运动 Execute 计数。下面是对“105 低拍后的 Stop”用例的断言，`stepBefore`、`moveExecute`、`stopExecute` 为该拍采样值，`failureId` 初值为 0。

```iecst
IF (stepBefore = 100) AND expectStopOnRestartScan AND (failureId = 0) THEN
    IF moveExecute OR NOT stopExecute OR (stHydAxisRef.iStep <> 200) THEN
        failureId := 10502;
    END_IF;
END_IF;
```

- [ ] **改动仲裁顺序。** 在 100、105 处理任何重发及赋值 `uiActiveMode` 之前先检查 EStop 和 Stop。命中停车时取消待发段，保留上一拍实际运动使能（原来高可继续轮询旧实例，原来低就保持低）。普通运行时才执行原 Start 和错误处理。已发现的相关 FB/轴故障必须保留下来并阻止发布成功。第 10 步仍按原优先级处理。对第 332 行启动参数映射也使用同一次仲裁结果，避免输掉仲裁的 Start 改写本段标尺。待发的真实启动仍须完成参数映射。
- [ ] **绑定传给底层的实际模式。** 用 `uiSentMode : UINT` 表示本拍实际使能的模式（0 表示全低），用 `uiPrevSentMode : UINT` 保存上一拍值。用 `bRestartPending : BOOL` 从同模式请求被受理起记录到重发实际被接受或取消。以下代码放在底层 FB 调用前，历史值只在本扫描末尾更新。

```iecst
uiSentMode := 0;
IF bCmdExecute THEN
    uiSentMode := uiActiveMode;
END_IF;
bMoveRising := (uiSentMode = 1) AND (uiPrevSentMode <> 1);
```

  在停车仲裁分支，将 `bCmdExecute` 取为 `uiPrevSentMode <> 0` 并维持原活动模式。正常进入 105 的低拍把 `bCmdExecute` 置 FALSE。新一次定位、速度或压力发令使用同一个 `uiSentMode` 分别比较 1、2、3。测试程序确认参数准备、低拍和重发都各执行一次。
- [ ] **回归并提交。** 在目标仿真工程重放上表五行，另测 EStop 和 Stop 同拍进入 300。运行 `python3 tests/test_hydaxis_p0_contract.py`。将仲裁和测试程序提交为 `修复液压轴换段期间的停车仲裁`。

## 任务 2　发布零终速定位自然完成

**文件**　`iec/FB_HydAxis.st`、`tests/test_hydaxis_p0_contract.py`、`tests/iec/PRG_HydAxisSegmentStoppedTest.st`。

**接口**　消费任务 1 的 `uiSentMode`、`uiPrevSentMode`、`bMoveRising` 和 `bRestartPending`。产生公开输出 `bSegmentStopped`、私有“本段是位置段”`bPositionOwned`、“本段零终速”`bZeroEndOwned` 和“本段已确认结束”`bStoppedLatched`。覆盖规格用例 2、3、8。

- [ ] **补失败断言。** 在现有 unittest 类加入下列接口测试。运行 `python3 tests/test_hydaxis_p0_contract.py`，确认首先失败在缺少输出声明。运行动态用例时在实际位置已达、内层 Busy 仍为 TRUE 的每一拍断言停稳输出为 FALSE。

```python
def test_segment_stopped_is_appended_to_axis_outputs(self):
    axis = SOURCE.split("FUNCTION_BLOCK FB_HydAxis\n", 1)[1]
    outputs = axis.split("VAR_OUTPUT", 1)[1].split("END_VAR", 1)[0]
    self.assertRegex(outputs, r"dwAlarmID\s*:\s*DWORD\s*;\s*bSegmentStopped\s*:\s*BOOL(?:\s*:=\s*FALSE)?\s*;")
```

- [ ] **在真正接受新命令时绑定本段。** 在三个运动 FB 统一调用之后检查本次实际 Execute 上升沿及该 FB 的 `Busy AND NOT Error`。任一模式成功接受都清除上一段完成锁存。仅定位启动设置 `bPositionOwned`，并使用此次调用已经传入的 `rEndVel` 确定 `bZeroEndOwned`。低拍和外部原始 `bStart` 都不构成接受事件。

```iecst
IF bMoveRising AND fbMoveContAbs.Busy AND NOT fbMoveContAbs.Error THEN
    bPositionOwned := TRUE;
    bZeroEndOwned := ABS(rEndVel) <= 0.001;
    bStoppedLatched := FALSE;
END_IF;
```

  对速度、压力的成功上升沿分别检查 `uiSentMode = 2/3`、`uiPrevSentMode <> uiSentMode` 和对应实例的 Busy/Error，清除三个旧段标志。新命令被拒绝时走已有报警出口，清除旧的放行结果。
- [ ] **确认自然结束并发布。** 在本扫描底层运动 FB 和 `fbHYD_ReadStatus` 都已执行后计算下列条件。把控制器状态值定义为可读的私有常量并核对 `HYD_ControllerStatus`（FINISHED=6，FAULT=7）。将“保存结果”和“本拍能发布”分别求值。报警、产生故障、初始化、急停、复位优先清除归属及锁存。单拍读状态无效只屏蔽发布。已知的普通抢占清除归属。由本实例正在执行的 Stop 导致的 CommandAborted 留给任务 3 处理。

```iecst
bAxisOK := fbHYD_ReadStatus.Valid AND (iAxisState <> cAxisFault) AND NOT bAlarm;
bNaturalComplete := bAxisOK AND bPositionOwned AND bZeroEndOwned
    AND (uiSentMode = 1) AND fbMoveContAbs.PositionReached
    AND fbMoveContAbs.InEndVelocity AND NOT fbMoveContAbs.Busy
    AND NOT fbMoveContAbs.CommandAborted AND NOT fbMoveContAbs.Error;
IF bNaturalComplete THEN
    bStoppedLatched := TRUE;
END_IF;
bSegmentStopped := bStoppedLatched AND bAxisOK AND (iAxisState = cAxisFinished)
    AND NOT bRestartPending
    AND ((iStep = 10) OR (iStep = 100));
```

- [ ] **验证生命周期并提交。** 零终速段运行后把外部 `uiEndSpd` 改成非零但不发 Start。确认原段完成后输出 TRUE，连续三个扫描仍为 TRUE。反向测试非零终速段运行中把输入改为 0，到位并维持终速时输出仍为 FALSE。分别重发位置段、改发速度段、改发压力段，确认旧结果清零。运行 `ctest --test-dir out/build/unixgcc -R 'movecontinuousabsolute|hydaxis_p0_contract' --output-on-failure` 并重放动态用例，提交为 `报告零终速位置段的停稳结果`。

## 任务 3　把普通 Stop 完成归属到被停的位置段

**文件**　`iec/FB_HydAxis.st`、`tests/iec/PRG_HydAxisSegmentStoppedTest.st`、`tests/test_movecontinuousabsolute_integration.c`。

**接口**　消费 `bPositionOwned`、`bZeroEndOwned`、`bNaturalComplete`、有效轴状态，产生在 200 返回 10 时可发布的 `bStoppedLatched`。覆盖规格用例 1、4、6、7。

- [ ] **写下失败时序。** 在目标 ST 中分别于接近阶段和非零终速持续阶段发 Stop。验证定位块已报 CommandAborted 而 Stop 仍 Busy 的扫描内输出为 FALSE，Stop 完成并回 10 后为 TRUE。在 C 的现有手动反馈夹具中补两条分支。参数 36 为 3.0、实际速度为 1.5 时零终速可自然完成。另起非零终速段发 Stop，保持 1.5 直到减速参考归零，Stop.Done 仍为 FALSE，随后反馈为 0 才允许 Done。另一次保持 1.5 超过该段实际 watchdog 时限，期望 Stop.Error。复用 `init_movecontinuousabsolute`、`set_axis_feedback`、`__HydMotion_framework_Publish`、`hold_true_scan`、`hold_stop_scan` 的现有调用顺序。用下列断言分别检查注入残速之后、释放残速之后、以及独立的超时分支。

```c
ASSERT_TRUE(IEC_VAL(stop.BUSY) && !IEC_VAL(stop.DONE), "Residual velocity keeps Stop pending");
ASSERT_TRUE(IEC_VAL(stop.DONE) && !IEC_VAL(stop.ERROR), "Settled Stop completes");
ASSERT_TRUE(IEC_VAL(stop.ERROR) && !IEC_VAL(stop.DONE), "Persistent residual motion times out");
```

  扩展已有的 `test_zero_end_settle_velocity_parameter_gates_inendvelocity` 时，继续推进 Publish 和 Move 轮询直到该条命令 Busy 释放，再验证自然完成。首拍完成竞态使用手动轴的零终速命令。把实际位置设在目标、实际速度设为 0，在核心下一扫描可结束定位时先轮询 Move，再执行 Stop 上升沿，让 Stop 内部 Scan 先观察自然完成。记录首拍 `Done=TRUE, Busy=FALSE` 和下一次对原 Move 的完成回执。C 层原有语义可以直接通过新增断言。此任务的红灯来自旧 ST 的主动 Stop 不发布停稳结果。
- [ ] **记住此次 Stop 的两项证据。** 进入 200 时快照 `bStopForPosition`，清零 `bStopSawBusy` 与 `bStopRefreshTried`。运动 FB 先于 Stop 调用，首次调用 Stop **之前**若已经发现旧 Move 的 Error 或 CommandAborted，要撤销该归属。首次调用 Stop **之后**缓存它的 Busy。后续由该 Stop 正常接管引发的 CommandAborted 维持 Stop 的归属。关联依据可写为：

```iecst
IF (iStep = 200) AND fbStop.Busy THEN
    bStopSawBusy := TRUE;
END_IF;
bStopQualified := bStopForPosition AND bStopSawBusy AND fbStop.Done
    AND NOT fbStop.Error AND bAxisOK AND (iAxisState = cAxisFinished);
```

  `bStopQualified` 必须在 Stop.Execute 被拉低**之前**读取或保存。CASE 用上一扫描的 Stop 结果和已采轴状态决定退出，退出当拍统一调用区拉低 Move/Stop Execute，再用本拍新读的有效 FINISHED 确认输出可以发布。这样下一次从 10 启动同一定位块时能产生真实上升沿。若确认停车的扫描暂时没有有效轴状态，在 200 保留待确认结果，恢复有效状态后判定。已经报错的路径去 900。已知有其他命令接管时撤销旧归属和锁存，避免该命令以后回到 FINISHED 时重新放行旧段。
- [ ] **处理首拍立即 Done。** 未见 Busy 时不走减速完成分支。若旧零终速 Move 仍保持 Execute 高、尚未取得自然完成回执，则在 200 **只多保留一个扫描**，设置 `bStopRefreshTried`，让统一调用区正常轮询原 Move。取得 `bNaturalComplete` 后锁存。下一扫描将 Move/Stop 都拉低并返回 10。这个额外扫描只用于读取原命令结果，不能产生新的 Move 上升沿。首次空闲 Stop、非位置段 Stop、状态无效或 FAULT 的首拍 Done 均不得新置位。已完成段上重复 Stop 不产生新的完成记录。
- [ ] **处理已过低拍的归属。** 上一拍 Execute 已低时，定位实例里的执行编号已清除，禁止为补读而重新拉高 Execute。一般配置在无本段回执时保持 FALSE。若部署工程已证明该轴唯一的运动命令入口就是本实例，可启用规格中的低拍回退，其条件为低拍前该零终速段已接受且仍执行，低拍后无新命令被接受，无故障，状态有效为 FINISHED。用一个私有部署常量 `cSoleAxisCommandSource` 显式选择该回退，通用版本初值 FALSE。测试工程的单入口和多入口配置分别验证 TRUE/FALSE，均不新增工艺输入引脚。
- [ ] **验证竞态、错误优先级并提交。** 在 Stop 首拍预扫描时分别注入零终速自然完成和核心故障，验明前者只有一份归属到旧段的结果，后者为 FALSE。测试抢占先于 Stop、主动 Stop 后旧 Move 报中断、EStop 与 Stop 同拍、报警复位、速度或压力段停车、Stop 超时。确保故障优先于确认 Done，下一条命令只能在完成后的新扫描触发。运行 `cmake --build --preset unixgcc --target test_movecontinuousabsolute_integration` 和 `ctest --test-dir out/build/unixgcc -R 'movecontinuousabsolute|stop_immediate_done|hydaxis_p0_contract' --output-on-failure`。提交为 `确认本次位置段的普通停车结果`。

## 任务 4　逐扫描验收与全量回归

**文件**　完成 `tests/iec/PRG_HydAxisSegmentStoppedTest.st` 的工艺步序与断言。实际扫描记录存放在 `out/`，结果随实施交付。

**接口**　从运行中的生产 FB 采集输入、底层回执、轴状态与公开输出。输出用例号、失败扫描、首个失败编号及下一段真实启动次数。

- [ ] **设置可重放的驱动。** 使用 1 ms 任务，等待轴完成初始化，每个场景开始前将 Start、Stop、EStop 置低至少一拍。在每拍轴调用前记录入口步号，在调用后记录出口步号、三个运动 Execute、两个停车实例 Execute、Move 的 Busy/PositionReached/InEndVelocity/CommandAborted/Error、Stop 的 Busy/Done/Error、ReadStatus.Valid/State、实际及参考速度、`bSegmentStopped`。实际速度取当前测试轴有效的反馈来源。计算各底层 Execute 的上升沿计数，保留每个失败场景的前一拍和后续停车拍。

```iecst
IF moveExecute AND NOT moveExecutePrev THEN
    moveStarts := moveStarts + 1;
END_IF;
moveExecutePrev := moveExecute;
IF expectRestart AND (moveStarts <> startsBeforeRestart + 1) AND (failureId = 0) THEN
    failureId := 801;
END_IF;
```

  `expectRestart` 在该次启动所属的底层 Execute 已应到达的拍末置位。同模式请求先经过低拍。再延长至少两个扫描，计数仍应只增加 1。首拍立即 Done 和故障竞态需要确定输入时序时，可在仿真工程用测试替身返回指定的底层回执，运行的仲裁和发布逻辑必须来自生产 `FB_HydAxis.st`。运动曲线与实际速度阈值由真实 C 库的集成测试验证。
- [ ] **按规格逐项签收。** 1 主动 Stop 的两个运动阶段，2 非零终速持续，3 零终速到位、参考未稳、最终完成，4 双阈值及超时，5 三个竞争窗口和首段同拍，6 自然完成与主动停车的两个顺序，7 无本段、故障、急停、复位和其他抢占，8 参数预装、保持/清零、低拍及下一段恰好启动一次。追加第 200 步消费 Done 同拍的 Start 负例。此沿不缓存，随后再次先低后高才启动。
- [ ] **运行自动化。** 在 WSL 仓库根目录执行：

```bash
cmake --preset unixgcc
cmake --build --preset unixgcc
ctest --test-dir out/build/unixgcc --output-on-failure
git diff --check
```

- [ ] **交付验收结果。** 交付 CTest 数量与失败项、使用的 ST 工程/运行时、规格用例 1–8 的逐扫描结果、下一段启动计数。若只有文本契约和 C 测试可运行，明确列出未执行的 ST 场景，保留“PLC 扫描验收待完成”状态。将新增的运行时断言和夹具提交为 `覆盖位置段停稳与重启的逐扫描回归`。
