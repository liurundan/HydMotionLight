# FB_HydAxis 上电空闲 Stop 的工艺确认

## 工艺契约

轴实例完成初始化、进入步 10 后，工艺层可以用普通 `bStop` 上升沿作为首条命令。轴处理完这次请求并回到可接受下一条命令的步 10 时，输出 `bSegmentStopped = TRUE`。工艺层可以跨扫描读取该电平，再给下一条 `bStart` 上升沿。上电后尚未收到 Stop 时，输出为 FALSE。

这个场景中，TRUE 表示“本次 Stop 已处理，控制器空闲，可以下发下一段”。需要机械实际静止才能执行的动作，例如关阀，还须满足该动作的有效零速反馈条件。底层空闲 Stop 的立即完成路径只检查控制器执行状态。[底层立即完成条件](../../../src/motion_interface.c)

## 基线和预期扫描

在基线 `f507a4c` 上，用生产 ST、真实 C 适配器和直压轴仿真复现。首条普通 Stop 当拍返回 `Done = TRUE`，`Busy = FALSE`，没有分配 Stop 编号；轴保持 `HYD_STATUS_IDLE = 0`。当前段结果发布条件要求匹配命令编号且轴状态为 `FINISHED`，因此工艺层持续读到 FALSE。现有逐扫描场景 26 明确断言了这一行为。[轴封装](../../../iec/FB_HydAxis.st) · [逐扫描用例](../../../tests/iec/PRG_HydAxisSegmentStoppedTest.st)

| 扫描 | 入口 → 出口 | 底层 Stop.Done（扫描末） | 当前输出 | 目标输出 |
|---|---|---|---|---|
| 初始化完成，未发命令 | 0 或 1 → 10 | FALSE | FALSE | FALSE |
| 收到普通 Stop 上升沿 | 10 → 200 | TRUE | FALSE | FALSE |
| 消费上一拍 Done，撤销 Stop.Execute | 200 → 10 | FALSE | FALSE | **TRUE** |
| 后续空闲扫描，状态仍有效且无命令 | 10 → 10 | FALSE | FALSE | **TRUE** |
| 收到并启动第一条运动命令 | 10 → 100 | FALSE | FALSE | FALSE |

表中时序以 Stop 首拍立即完成、每拍状态有效为前提。步 200 沿用已有等待规则，在能够消费有效回执的扫描才返回。工艺层应在初始化完成后产生 Stop 上升沿；初始化期间已为高并一直保持的电平不会在步 10 产生新沿。

## 轴层实现

生产改动集中在 `iec/FB_HydAxis.st`，复用现有 Stop 状态机、底层回执和工艺输出。新增一个私有 BOOL `bIdleStopAck`，初值 FALSE，并用常量 `cAxisIdle` 表示 `HYD_STATUS_IDLE`。[轴状态枚举](../../../include/common_types.h)

1. **取得确认。** 在步 200 现有的 `fbStop.Done AND fbHYD_ReadStatus.Valid` 分支消费回执。要求 `uiActiveMode = 0`、`iAxisState = cAxisIdle`、`fbStop.CommandID = 0`、`fbHYD_ReadStatus.COMMANDID = 0`。这是本实例尚未选中过运动模式且轴上没有当前直接命令的情形。沿用现有急停、错误、报警和 `CommandAborted` 的处理优先级。
2. **发布与保持。** CASE 使用上一拍回执。必须等本拍统一调用区刷新 `ReadStatus`、处理返回时的新故障并计算 `bAxisOK` 后，再发布。仅在 `iStep = 10`、`bAxisOK`、轴仍为 IDLE 且当前命令编号仍为 0 时保留 `bIdleStopAck`。对外将这个结果与现有段停稳表达式取 OR。
3. **撤销。** 离开步 10、状态无效、发生故障或出现其他命令编号的当拍清除私有位。条件恢复后需新的普通 Stop 回执才能再次产生空闲确认。启动运动前重复发 Stop 仍走 10 → 200 → 10，每次受理时先撤销旧确认。

此前规格中的自然定位完成、位置段主动停车、速度段和压力段停车继续使用各自的归属判据。本规格修订其中“上电后首条空闲 Stop”的工艺输出预期；`bStoppedLatched`、段编号和轴的 `FINISHED` 状态仍由原有段逻辑产生。[位置段规格](2026-12-07-hydaxis-position-segment-stopped-design.md) · [速度与压力段规格](2026-12-08-hydaxis-service-segment-stopped-design.md)

## 验收

| 情形 | 工艺层应观察到的结果 |
|---|---|
| 上电空闲 → 首条 Stop → 保持空闲 → Start | 输出依次为 FALSE、FALSE、TRUE、保持 TRUE、FALSE。新运动只得到一个 Execute 上升沿。 |
| 步 10 的首次 Start 与 Stop 同拍 | 普通 Stop 优先。三个运动 FB 均无启动沿；回步 10 时允许空闲确认。 |
| 已确认后再次发普通 Stop | 进入 200 时旧确认清零。当拍无抢占且随后正常回到 10 时，可再次确认。 |
| 已确认后状态无效，或消费 Done 当拍新读到外部命令编号 | 当拍输出 FALSE。即使后来恢复到有效 IDLE 且编号为 0，旧确认也不会重现。 |
| 相关故障、急停、Stop 被抢占或已有运动段 | 故障和急停走原有退出路径。被抢占或其他命令的完成回执不能产生本次成功；已运行段按原有命令编号检查发布结果。 |

逐扫描回归已纳入“状态恢复后旧确认不重现”和“消费 Done 当拍当前轴编号变化”两个反例；真实 ST/C 联调用例覆盖首条 Stop 的确认、保持和首次运动启动。[实施计划](../plans/2026-12-11-hydaxis-idle-stop-ack.md)
