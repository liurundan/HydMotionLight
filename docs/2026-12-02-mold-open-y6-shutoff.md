# 105 卧式注塑机开模结束时 Y6 的关断判据

**技术审阅稿 · 2026-12-02**

开模目标为 300 mm，末段终速为 0。现场采用 1 mm 到位容差，是为了让停在 299.4 或 299.6 mm 的模板也能结束开模，避免自动循环一直等待。当前工艺在模板经过 299 mm 时即撤销 Y6，并触发轴 Stop。此时模板可能仍在运动，泵也可能继续供油。

**建议保留 1 mm 容差，让开模末段自然减速完成。** 工艺层用本次零终速位置命令的完成状态确认本轴已撤掉泵速请求，再用伺服实际零速确认决定何时关 Y6。正常收尾可复用现有轴接口，改动集中在 PLC 开模末段。

## 1. 现场波形里的 700 ms 是什么

两次采集和控制周期均为 1 ms，转速按 10 rpm/计数换算。以下以 PLC 输出 Y6 的下降沿为关阀指令时刻，波形未记录阀芯实际闭合时刻。

| 现场观测量 | PLC 容差 0 mm | PLC 容差 1 mm |
|---|---:|---:|
| Y6 下降沿时的模板位置 | 300.02 mm | 299.04 mm |
| Y6 下降沿时的模板速度 | 88.2 mm/s | 106.5 mm/s |
| Y6 下降沿到 `bStop` 上升沿 | 1 ms | 1 ms |
| Stop 上升沿的泵速请求 | 5.2 rpm | 68.4 rpm |
| Stop 上升沿的实测泵速 | 29.3 rpm | 87.9 rpm |
| Stop 上升沿到泵速请求归零 | 700 ms | 700 ms |
| Y6 下降沿后的压力峰值 | 2.55 bar | 44.43 bar |
| 记录末 1 秒模板位置中位数 | 302.98 mm | 301.60 mm |

两次普通 Stop 都使用末段的 `uiDec = 700 ms`。位置模式接收 Stop 后，库从当拍**规划速度**重新计算到零的斜坡，再按 105 曲肘机构的当前位置换算流量和泵速请求。1 mm 这组关阀指令发出后仍有较大的供油请求，压力从约 0.53 bar 爬到 44.43 bar。0 mm 这组在 Stop 时只剩 5.2 rpm 请求，因而同样的停车时间没有产生相近的压力峰值。现场的 `pidtype=2` 选择压力 PI，本次收尾时序由位置模式的规划与 Stop 逻辑决定。[0 mm 波形](data_deg/bug/vofa_waveform_20261202_093405_tor0.csv) · [1 mm 波形](data_deg/bug/vofa_waveform_20261202_094529_tor100.csv) · [普通 Stop 的减速时间](../iec/FB_HydAxis.st#L579) · [停车初速度](../src/motion_control.c#L2365) · [停车斜坡与泵速请求](../src/motion_control.c#L3579)

## 2. 哪个状态能用于关阀

| 信号 | 零终速位置段中的含义 | 工艺用途 |
|---|---|---|
| `fbHydAxis.bPositionReached` | 模板沿开模方向进入轴的位置容差，条件可在运动中成立 | 观察何时到达位置门槛 |
| `fbHydAxis.bDone` | 映射到 `fbMoveContAbs.InEndVelocity`。进入终点区域后，一拍实测模板速度进入停稳带即可锁存，此时规划仍可能给油 | 确认本次末段已达到终速条件 |
| `HYD_ReadStatus.VALID AND STATE = 6` | 对本次自然完成的零终速位置段，库检查位置、参考速度和实测速度，清零本轴的泵速请求与规划流量，再发布 `HYD_STATUS_FINISHED` | 确认本轴运动命令已经完成 |
| 伺服实际零速确认 | 驱动器确认泵已停转，或实测泵速在经现场确认的零速带内稳定 | 与运动命令完成条件共同放行 Y6 |

外层 `bBusy` 在位置运行步固定为真，`bStandStillOrAllowUpdate` 在这个运行步也为真。两者均不能单独用于关阀。`FB_HydAxis` 内部已读取轴状态，但 `iAxisState` 是私有变量；工艺层可以通过 `stHydAxisRef.iAxisID` 调用现有的 `HYD_ReadStatus`。[IEC 状态读取与输出映射](../iec/FB_HydAxis.st#L607) · [终速锁存](../src/motion_control.c#L3728) · [位置段完成条件](../src/segment_completion.c#L139) · [完成时清零并发布状态](../src/state_reporter.c#L319)

## 3. 仿真验证了什么

上一轮验证按 105 曲肘机构、`pidtype=2`、1 ms 周期运行，开模末段目标 300 mm、终速 0，加减速时间分别为 500 和 700 ms。对象模型采用 20 ms 纯滞后。下表是轴位置容差设为 1 mm 时，IEC 底层运动接口的逐拍结果。299.4 和 299.6 mm 两组人为固定了模板最终位置，用来验证现场担心的提前结束情形。

| 仿真工况 | `bDone` 首次为真时 | `FINISHED` 首次成立时 |
|---|---|---|
| 正常减速 | 300.256 mm，泵速请求 0 rpm | 同拍，泵速请求 0 rpm |
| 模板停在 299.4 mm | **泵速请求 50.2 rpm** | 24 ms 后，299.4 mm，泵速请求 0 rpm |
| 模板停在 299.6 mm | **泵速请求 36.4 rpm** | 18 ms 后，299.6 mm，泵速请求 0 rpm |

正常减速这一组在 299.071 mm 就置位了 `bPositionReached`，当时泵速请求仍为 74.1 rpm。另一次使用库默认轴位置容差 0.0001 mm，模板固定在 299.4 mm，至仿真结束仍未得到 `FINISHED`。这说明**只放宽 PLC 的到位比较，轴本身仍可能一直等待**。参数 0 的单位是 mm，在创建位置段时复制进该段。应在启动末段前写入 1.0，多段共用同一轴时按各段要求恢复或重设。[参数定义](../include/common_types.h#L565) · [轴默认容差](../src/motion_control.c#L4039) · [位置段复制参数](../src/motion_interface.c#L177)

前次验证中 6 项相关回归测试通过。上述逐拍结果来自 C/IEC 接口仿真，外层 ST 输出按源码映射核对。现有两份实机 CSV 未采集 `bDone` 和 `STATE`；新时序对实机压力峰值的改善幅度仍需复测。[零终速接口回归](../tests/test_movecontinuousabsolute_integration.c#L1054) · [105 开模对象仿真](../tests/test_toggle_flow_percent_integration.c)

## 4. PLC 开模末段的建议时序

第一轮讨论提出，进入容差后保持 Y6 打开，确认模板停稳，再发普通 Stop 并等泵停。第二轮验证表明，现有零终速位置段已经具备自然完成判据。**正常开模推荐使用自然完成路径**，省去额外的 Stop 握手。工艺确需中途取消动作时，仍走原有停止流程。

1. 启动本次开模末段前，将轴位置容差写为 1.0 mm，设目标 300 mm、`uiEndSpd = 0`。末段已受理后才启用本段完成判断，避免沿用上一段的状态。
2. 模板经过 299 mm 时保持 Y6 打开，轴继续按原末段规划减速。工艺层读取有效的轴状态，并结合本段 `bDone`、`bAlarm` 判断正常完成。
3. 本段正常完成且伺服实际零速确认后，撤销 Y6 并放行下一工艺步。等待期间沿用开模超时和报警处理。

以下为在**已受理的开模末段**内使用的判据示意。`bServoZeroSpeed` 代表现场驱动器的零速确认，变量名需对应实际 PLC 工程。

```iecst
fbOpenStatus(AXISID := stHydAxisRef.iAxisID, ENABLE := TRUE);

bOpenMoveFinished := fbOpenStatus.VALID
                     AND (fbOpenStatus.STATE = 6)  (* HYD_STATUS_FINISHED *)
                     AND fbHydAxis.bDone
                     AND NOT fbHydAxis.bAlarm;

bAllowCloseY6 := bOpenMoveFinished AND bServoZeroSpeed;
```

## 5. 上机前需要审阅的两点

- **1 mm 的验收口径。** 若工艺只要求开模达到至少 299 mm，底层正向到位门槛与该要求相符。若要求停稳后仍在 299～301 mm，两份原始波形的最终位置都超出上限。此时放行下一步前还需复核最终位置，并结合末段速度和减速起点校准停车距离。[正向开模的位置判据](../src/segment_completion.c#L39)
- **实机关阀时刻。** 在现有 Y6、Stop、模板位置与速度、泵速请求、实测泵速和压力通道旁，加采 `fbHydAxis.bDone`、`fbOpenStatus.STATE` 和伺服零速确认。覆盖正常到位及停在 299.4/299.6 mm 的工况，核对 Y6 下降沿前本轴已完成、泵已停转，再记录关阀后压力峰值与停稳位置。44.43 bar 是旧时序的对照值，允许峰值和泵零速带应按现场工艺要求确认。
