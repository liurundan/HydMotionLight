# FB_HydAxis 位置段停稳与下一段启动规格

2026-12-07 修订。初始复核基线为 `1c1a844`。共享轴修订以 `a27d570` 复现的两个抢占场景为验收基线。

## 1. 工艺接口

在 `FB_HydAxis.VAR_OUTPUT` 末尾追加 `bSegmentStopped : BOOL`，初值为 FALSE。TRUE 表示**本实例接受的最近一个位置段已经结束，控制器在结束时确认速度满足该路径的停稳条件，并且此时可以接收下一条运动命令的上升沿**。

工艺层启动位置段后进入等待步。如需在途中结束运动，只发一次 `bStop` 上升沿，然后继续等待同一个 `bSegmentStopped`。读到 TRUE 后，在后续扫描发下一次 `bStart` 上升沿。两次启动之间，`bStart` 必须被采到至少一次 FALSE。第 200 步不缓存提前发来的启动沿。

该输出保持本段结束的结果。首次上电空闲时为 FALSE，首段仍用原有空闲启动流程。非零终速的工艺若需要连续换段，可以继续使用 `bPositionReached` 或 `bDone` 选择交接时刻。速度段、压力段的到达信号沿用各自语义；这两种段被本实例 Stop 停稳时同样置位 `bSegmentStopped`，见[2026-12-08 速度/压力段停稳规格](2026-12-08-hydaxis-service-segment-stopped-design.md)。输出针对本次定位命令的结果，持续检测外力导致的后续滑移属于另一种测量需求。

## 2. 已核对的执行路径

| 情形 | 当前实现与判据 |
|---|---|
| 非零终速到位 | 按所选方向进入位置容差或越过目标后锁存 `PositionReached`，随后进入持续速度段。满足终速条件时锁存 `InEndVelocity`，定位块继续 Busy。两个到达位都为 TRUE 时，轴仍可以运动。 |
| 零终速自然结束 | 核心把终速幅值 ≤ 0.001 mm/s 作为零终速处理。到位后维持位置规划，按方向判定位置已达，并同时检查速度参考和实际速度的绝对值是否 ≤ 本段停稳容差。参数 36 的正值优先，其次使用正的速度容差，最后回退到 0.01 mm/s。完成时记录本条定位命令，定位块读到记录后清除自己的 Busy。方向到位判据允许越过目标，它不保证最终位置处在对称误差带内。 |
| 运动中接受 Stop | Stop 接管并清除原连续定位上下文。位置段和终速持续段均从当前规划速度开始，按 `uiDec` 的毫秒时间减速，库将有效时间归一到至少 100 ms。原 Move 可先报 `CommandAborted` 并清除 Busy。Stop 完成要求减速指令幅值 < 0.001 mm/s **且**实际速度绝对值 < 0.01 mm/s，不依赖原目标位置。残余速度长期不满足条件会进入超时故障。参数 36 只用于零终速自然定位。 |
| 工艺层当前输出 | 位置模式的 `bDone` 映射 `InEndVelocity`。`bBusy` 在步 100/105 恒为 TRUE，在步 200 也为 TRUE。主动停车成功回 10 后，`bBusy` 和 `bDone` 均为 FALSE。自然定位完成后外层仍在 100。`bStandStillOrAllowUpdate` 在正常运行、初始化和报警等待时均可能为 TRUE。 |

以上速度均为 mm/s。实轴反馈来自 `stHydAxisRef.rActVelocity`，内置仿真使用核心仿真反馈。实际速度为零的单个采样可能出现在尚未启动、反向换向或堵转时。IEC 封装负责命令仲裁与结果发布，C 适配器提供命令编号并在停车前核对归属。现有的停车曲线、阈值和位置完成判据作为验收基线。

源码依据见[位置规划器](../../../src/motion_planner.c)、[连续定位和 Stop 接管及完成](../../../src/motion_control.c)、[位置与双速度判定](../../../src/segment_completion.c)、[IEC 命令适配器](../../../src/motion_interface.c)、[阈值](../../../include/hyd_config.h)、[时间归一化](../../../include/motion_time.h)和[轴封装](../../../iec/FB_HydAxis.st)。

## 3. 怎样将结果归属到本次位置段

共享轴通过以下 IEC 引脚关联命令。编号按轴生成，0 表示没有已确认的直接命令。工艺层使用 `FB_HydAxis` 时由封装完成编号传递。

| 接口 | 语义 |
|---|---|
| `HYD_ReadStatus.COMMANDID`（UDINT）、`COMMANDKIND`（INT） | 有效读取时返回该轴当前或保留完成状态的直接命令编号与种类。连续绝对定位为 2，Stop 为 5。新命令取得轴后读到新编号，即使两条命令同类型。 |
| `HYD_MoveContinuousAbsolute.COMMANDID`（UDINT） | 本实例成功启动定位时返回其编号。`FB_HydAxis` 保存该编号跨越 Execute 低拍。 |
| `HYD_Stop.EXPECTEDCOMMANDID`（UDINT） | 输入 0 保留整轴 Stop 用法。输入本段编号时，C 适配器在首拍内部扫描之后、实际接管之前核对轴的当前编号。编号不符时返回 `CommandAborted`，外部运动继续执行。 |
| `HYD_Stop.COMMANDID`（UDINT） | 实际接管后返回这次 Stop 自己的编号。首拍立即 Done 或被拒绝时编号为 0。在 Busy 期间另一命令取得轴，原 Stop 返回 `CommandAborted` 并清除 Busy 和 Done。 |

**启动。** 以实际传给 `fbMoveContAbs` 的 Execute 上升沿及该次调用成功置 Busy 为本段接受点，同时记住这次调用使用的有效 `rEndVel` 是否属于零终速。外部 `bStart` 上升沿和底层 Execute 上升沿在同模式换段时隔着一个低扫描。工艺层提前准备下一段 `uiEndSpd`、改变标尺或切换模式输入，都不应重释正在执行的旧段。

**自然结束。** 处理已接受的零终速位置段，在底层 FB 调用后同时观察到 `PositionReached AND InEndVelocity AND NOT Busy AND NOT CommandAborted AND NOT Error`，并确认本轴状态有效、无故障，才能锁存本段结束。这里读的是 `fbMoveContAbs.Busy`。底层在零终速减速期间也能先锁存 `InEndVelocity`，而 Execute 低拍本身又会清除 Busy 和到达位。两个现象都必须覆盖。

**主动停车。** 接受普通 Stop 时保存当前已接受的位置段归属并取消待发换段。保持 `fbStop.Execute` 直至得到结果。记录本次 Stop 在发起拍是否实际进入 Busy，在正常减速路径，只有本次 Stop 随后返回 Done、轴状态有效且为 `HYD_STATUS_FINISHED`、无相关故障，才可在返回 10 时置位。不要求原目标已达，也不要求原 Move 的 `CommandAborted` 和 `fbStop.Done` 同拍出现。ST 先执行 CASE 再调用底层 FB，离开 200 的扫描会把 `fbStop.Execute` 拉低并清除 Done，所以必须先保存本次结果，再对外发布。

**Stop 首拍立即 Done。** C 适配器先运行一次核心扫描。若此时核心不在 STARTING、RUNNING、HOLD，Stop 可立即返回 Done，未进入 Busy，也未重新检测速度。这条路径包括已完成、空闲和故障。若本实例已接受的零终速段恰在该扫描自然完成，采用该段自然完成证据。若 Move 输出尚未刷新，在撤销其 Execute 前再读取一次完成结果。

同模式低拍会清除定位块实例中的执行编号，封装仍保留启动时取得的编号。零终速段恰在该窗口自然完成时，要求有效的 FINISHED、命令种类为连续绝对定位，且 `ReadStatus.COMMANDID` 匹配该位置段。实际接管并减速的分支则要求 Stop.Done、有效的 FINISHED、命令种类为 Stop，且当前编号匹配本实例取得的 Stop 编号。后续其它命令的 FINISHED 不能放行旧段。普通 Stop 被抢占时封装离开 200，保持 `bSegmentStopped = FALSE`。EStop 始终按整轴停车处理。[Stop 首拍及定位实例复位](../../../src/motion_interface.c) · [状态输出](../../../iec/FB_HydAxis.st)

**保持与清除。** 自然结束可在步 100 发布，主动停止在返回 10 后发布。初始化、急停、故障、复位清除本段结果。新运动命令实际接受后清除旧结果，位置、速度和压力三种启动均适用。在已有换段待发、Stop 尚未返回或轴状态无效的扫描，对外输出 FALSE，防止同一结果放行第二次启动。已完成的旧段可保留内部归属直到待发命令接受或被取消。继发的空闲 Stop 不能创造新的段完成记录。主动 Stop 以外的命令抢占也不能使被抢占的旧段报停稳。

## 4. Stop 与换段的扫描顺序

基线版本的第 100 步先处理 Start，后处理 Stop，第 105 步直接返回 100，重发高拍也会自动拉高运动 Execute。修订后的仲裁覆盖这三个窗口。

| 本扫描开始时的情形 | 有普通 Stop 上升沿时要求的动作 |
|---|---|
| 步 10，Start 与 Stop 同拍 | 优先处理 Stop。此次 Start 未被接受，没有位置段可产生新结果。 |
| 步 100，运动中，Start 与 Stop 同拍 | 停当前已接受段。仲裁先于修改活动模式、创建待发命令或给任何运动 FB 新 Execute 上升沿。 |
| 同模式换段，扫描入口为 105 | 接受 Stop 并取消待发段。旧段若仍执行，由 Stop 接管。不能吞掉该沿，也不能在离开停车步后补发已取消的段。 |
| 105 的低拍已完成，扫描入口为 100，原本准备产生新的 Execute 上升沿 | Stop 先于重发。即使外部没有新的 Start，该拍也须抑制自动拉高运动 Execute。旧段的底层 FB 输出虽被低拍清除，仍须保留已接受段归属用于本次 Stop。 |
| 步 200，减速进行中或本扫描才消费 Done | 此拍 Start 不受理。正常完成后对外给出结果，后续扫描用新的 Start 上升沿启动一次。 |

普通 Stop 和 EStop 同拍时沿用急停优先级，急停和故障不能发布正常段完成。正常同模式换段仍需经过一个 Execute 低扫描。只用扫描末尾的 `iStep = 100` 无法识别待发高拍，因为 105 在运动 FB 调用前已经把步号改回 100。实现应按实际发送的 Execute 和待发命令记录这一阶段。

## 5. 验收

逐扫描记录外部 Start/Stop、入口与出口步号、各运动 FB 的 Execute、Move 的 Busy/PositionReached/InEndVelocity/CommandAborted/Error、Stop 的 Busy/Done/Error、有效轴状态、实际速度和 `bSegmentStopped`。每个需要重启的用例以**下一条运动命令实际收到且仅收到一次启动上升沿**结束。

| 用例 | 必须观察到的结果 |
|---|---|
| 1. 非零终速，在到位前和进入终速持续阶段后分别发 Stop | 原 Move 失去执行权、Stop 仍 Busy 时输出 FALSE。Stop 正常结束并回 10 时输出 TRUE，可启动下一段。到位前停车用例的最终位置无需满足原目标。 |
| 2. 非零终速到位，暂不发 Stop | 即使两个到达位已置位，停稳输出仍为 FALSE，终速持续运动和连续换段均可执行。 |
| 3. 零终速自然完成 | 到位后安排一拍实际速度进入容差、速度参考仍超限。即使 InEndVelocity 提前置位，输出仍为 FALSE。确认本条定位命令完成后输出保持 TRUE，可从 100 发起下一段。 |
| 4. 两套速度阈值 | 参数 36 设 3 mm/s，在已到位且参考满足容差时，实际速度 1.5 mm/s 可满足零终速定位。另起运动段发 Stop，保持相同残速时不得放行。随后降到 Stop 阈值内可以完成，持续超时则报错并保持 FALSE。 |
| 5. Start 与 Stop 同拍，分别请求同模式、不同模式 | 只停旧段，新运动 FB 没有上升沿。另测 105 低拍和其后待发高拍各一次单扫描 Stop 脉冲，两种相位均能停旧段，取消的命令不会补发。 |
| 6. Stop 恰逢零终速自然完成 | 分别覆盖核心先完成、Stop 实际接管两种顺序。只形成一个本段结果，并在可受理新命令时发布。 |
| 7. 无位置段、故障及其它抢占 | 首次空闲 Stop、速度或压力段 Stop、核心故障时的首拍立即 Done、Stop 超时、急停、其它运动命令抢占均不能产生位置段成功结果（速度/压力段 Stop 会产生 `bSegmentStopped`，但仍不报位置到达，见[2026-12-08 规格](2026-12-08-hydaxis-service-segment-stopped-design.md)）。故障复位后历史结果为 FALSE。 |
| 8. 结果生命周期与参数归属 | 修改尚未下发的下一段终速不能改变本段判据。Stop 期间及消费 Done 当拍的 Start 均不排队。新段接受后旧结果清零，同模式重发低拍无假完成，工艺连续读取 TRUE 不会自动触发多次启动。 |
| 9. 低拍发生外部接管 | 外部 Move 取得轴后，迟到的本地 Stop 使用旧定位编号。它返回 CommandAborted，Stop 没有取得新编号，外部 Move 保持 Busy，旧段停稳输出为 FALSE。 |
| 10. 本地 Stop 减速时被外部接管 | 原 Stop 在轮询时清除 Busy 并报告 CommandAborted。无论对方继续运动，还是另发同类型 Stop 并已完成，原实例的 Done 与工艺放行位均为 FALSE。 |

离线验收包括 ST 逐扫描回归、直接调用 C/IEC 适配器的命令编号回归，以及把生产 ST、PLCopen XML 中的真实适配器与 HydroMotionLib 链接起来的四个场景。覆盖正常重启、两个共享轴抢占反例、低 16 位相同但完整编号不同、软复位和无效状态。编号仅在同一轴实例的生命周期内使用；重新创建轴或重新初始化框架后应重新取得编号。[逐扫描测试](../../../tests/iec/PRG_HydAxisSegmentStoppedTest.st) · [C 适配器回归](../../../tests/test_command_ownership.c) · [真实 ST/C 联调](../../../tests/iec/real_core/run_hydaxis_real_core.py)
