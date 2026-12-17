# HydMotionLight IEC 接口使用文档 V1.1

## 1. 概述

HydMotionLight 是面向伺服泵控注塑机液压系统的运动控制库，提供 PLCopen 风格的 IEC 61131-3 功能块接口。PLC 程序通过调用这些功能块，实现合模、注射、保压、顶出等液压控制流程。

### 1.1 适用场景

- 伺服泵驱动的注塑机液压系统
- 支持位置控制、速度/流量控制、压力闭环控制三种模式
- 支持 Recipe（配方多段）模式和 Direct（直接单段）模式

### 1.2 架构定位

IEC 接口层位于 PLC 运行时与核心控制引擎之间，负责：
- FB 实例池管理与轴资源分配
- 命令仲裁（Recipe/Direct 模式互斥）
- 所有权追踪（`_EXEC_ID` / `_PENDING` 两阶段模型）
- 信号映射（PLCopen 标准输出：ACTIVE / BUSY / DONE / ERROR / COMMANDABORTED）
- 提供全局八通道调试变量读取接口，供 PLC 转发给显示或存储工具

> 接口定义参见 [motion_interface.h](include/motion_interface.h#L1-L381)，命令分发实现参见 [motion_interface.c](src/motion_interface.c#L1-L1035)

---

## 2. 公共数据结构

### 2.1 HYD_AXISMOTION — 轴运动数据通道

`HYD_AXISMOTION` 是 MoveProfile 功能块的双向数据通道，包含输入侧（设定参数）和输出侧（反馈数据）。

| 字段 | 类型 | 方向 | 说明 |
|------|------|------|------|
| `SEGMENTTAG` | USINT | IN/OUT | 段标签，对应工艺类型枚举值 |
| `PLANNER` | USINT | IN/OUT | 规划器类型：0=位置规划，1=时间规划 |
| `MODE` | USINT | IN/OUT | 控制模式：0=位置，1=速度斜坡，2=压力闭环 |
| `ENDCONDITION` | USINT | IN/OUT | 结束条件：0=位置，1=时间，2=压力，3=流量，4=手动 |
| `DIRECTION` | USINT | IN/OUT | 方向：0=自动，1=伸出，2=缩回，3=保持 |
| `SETPOSITION` | REAL | IN | 目标位置 |
| `SETVELOCITY` | REAL | IN | 目标速度（速度/流量模式下表示目标速度） |
| `SETFLOW` | REAL | IN | 目标流量（速度/流量模式下表示目标流量） |
| `SETPRESSURE` | REAL | IN | 目标压力 |
| `ACCELERATION` | REAL | IN | 加速度 |
| `DECELERATION` | REAL | IN | 减速度 |
| `DURATION` | REAL | IN | 持续时间 |
| `PRESSURERAMPRATE` | REAL | IN | 压力斜坡速率 |
| `ACTPOSITION` | REAL | OUT | 实际位置反馈 → AXIS_REF |
| `ACTVELOCITY` | REAL | OUT | 实际速度反馈 → AXIS_REF |
| `ACTFLOW` | REAL | OUT | 实际流量反馈 → AXIS_REF |
| `ACTPRESSURE` | REAL | OUT | 实际压力反馈 → AXIS_REF |
| `TIMESTAMP` | REAL | OUT | 时间戳 |

> 枚举值定义参见 [common_types.h](include/common_types.h#L29-L69)

### 2.2 枚举常量速查

**控制模式 (MODE)**
| 值 | 含义 |
|----|------|
| 0 | 位置控制 `HYD_MODE_POSITION` |
| 1 | 速度斜坡 `HYD_MODE_SPEED_RAMP` |
| 2 | 压力闭环 `HYD_MODE_PRESSURE_CLOSED_LOOP` |

**结束条件 (ENDCONDITION)**
| 值 | 含义 |
|----|------|
| 0 | 到达目标位置 `HYD_END_POSITION` |
| 1 | 时间到期 `HYD_END_TIME` |
| 2 | 达到目标压力 `HYD_END_PRESSURE` |
| 3 | 达到目标流量 `HYD_END_FLOW` |
| 4 | 手动/持续运行 `HYD_END_MANUAL` |

**方向 (DIRECTION)**
| 值 | 含义 |
|----|------|
| 0 | 自动 `HYD_DIRECTION_AUTO` |
| 1 | 伸出（合模/注射）`HYD_DIRECTION_EXTEND` |
| 2 | 缩回（开模/退回）`HYD_DIRECTION_RETRACT` |
| 3 | 保持（保压）`HYD_DIRECTION_HOLD` |

**缓冲模式 (BUFFERMODE)**
| 值 | 含义 |
|----|------|
| 0 | 中止当前运动并立即执行 `HYD_BUFFER_MODE_ABORT` |
| 1 | 等轴空闲后执行 `HYD_BUFFER_MODE_BUFFER` |

**控制器状态 (STATE)**
| 值 | 含义 |
|----|------|
| 0 | 空闲 `HYD_STATUS_IDLE` |
| 1 | 就绪 `HYD_STATUS_READY` |
| 2 | 运行中 `HYD_STATUS_RUNNING` |
| 3 | 保持 `HYD_STATUS_HOLD` |
| 4 | 降级 `HYD_STATUS_DEGRADED` |
| 5 | 段完成 `HYD_STATUS_SEGMENT_COMPLETE` |
| 6 | 完成 `HYD_STATUS_FINISHED` |
| 7 | 故障 `HYD_STATUS_FAULT` |

---

## 3. 框架生命周期函数

PLC 主程序必须在每个扫描周期按以下顺序调用框架函数：

```
Init → [Retrieve → Publish] 循环 → Cleanup
```

| 函数 | 调用时机 | 说明 |
|------|----------|------|
| `__HydMotion_framework_Init()` | PLC 启动时调用一次 | 初始化 FB 实例池，清零所有轴实例 |
| `__HydMotion_framework_Retrieve()` | 每周期起始 | 反馈数据由各命令函数或工艺层直接更新 |
| `__HydMotion_framework_Publish()` | 每周期末尾 | 驱动所有 FB 实例的 Scan() 运算，输出 PUMP_SPEED；仿真模式下自动闭合反馈环 |
| `__HydMotion_framework_Cleanup()` | PLC 退出时调用 | 释放资源（当前为空操作） |

> 参见 [motion_interface.c](src/motion_interface.c#L222-L281)

---

## 4. 功能块接口详细说明

### 4.1 HYD_CREATEMOTION — 创建运动控制实例

创建并初始化一个运动控制 FB 实例，返回轴 ID 供后续 FB 使用。

**接口定义**

| 参数 | 类型 | 方向 | 说明 |
|------|------|------|------|
| `EN` | BOOL | IN | 使能（IEC 标准） |
| `ENO` | BOOL | OUT | 使能输出 |
| `USE_RECIPE` | BOOL | IN | `TRUE`=配方模式，`FALSE`=直接模式 |
| `FLOW_TO_PUMPSPEED` | REAL | IN | 流量→泵速转换增益 [rpm/(L/min)]，PLC 初值 20.0 |
| `PUMPSPEED_LIMIT` | REAL | IN | 泵速上限 [rpm]，PLC 初值 1800.0 |
| `USE_SIMULATION` | BOOL | IN | `TRUE`=启用内部仿真反馈 |
| `AXISID` | SINT | OUT | 分配的轴 ID（后续 FB 引用此 ID） |
| `BUSY` | BOOL | OUT | 创建中 |
| `DONE` | BOOL | OUT | 创建完成 |
| `ERROR` | BOOL | OUT | 错误标志 |
| `ERRORID` | WORD | OUT | 错误码 |

**调用示例**

```pascal
// 声明
fbCreateMotion : HYD_CREATEMOTION;
axisId : SINT;

// 代码
fbCreateMotion(EN := TRUE,
               USE_RECIPE := TRUE,
               FLOW_TO_PUMPSPEED := 20.0,
               PUMPSPEED_LIMIT := 1800.0,
               USE_SIMULATION := FALSE);

IF fbCreateMotion.DONE THEN
    axisId := fbCreateMotion.AXISID;  // 获取轴ID
END_IF
```

**注意事项**
- 每个 `CREATEMOTION` 分配一个 FB 实例，最大实例数由 `HYD_MAX_AXIS_MOTION` 配置
- `DONE=TRUE` 后才能使用返回的 `AXISID` 进行后续操作
- 仅调用一次，重复调用无效（`DONE` 已为 TRUE 时跳过）
- PLC 未连接的泵引脚由 XML 预填 20.0 和 1800.0，对应 90 L/min。手写 C 调用把增益和转速同时置零（0/0）时，沿用库初始化的 20/1800。显式传入 20/0 则将泵速上限设为零，泵输出禁用。其余组合要求有限增益 > 0、有限转速 ≥ 0，非法配置报 `HYD_DIAG_CODE_RUNTIME_CONFIG_INVALID`。

**泵标定与生效顺序**

每轴选用一套标定来源。建轴时可提供增益和转速上限。需要调整这对值时，可在停稳后用 `HYD_WriteParameter` 写 23/24。采用物理标定的机型在建轴完成后写齐 28/29/30，再发运动指令。

| 参数号 | 参数 | 单位及取值 | 默认值或读回 |
|--------|------|------------|--------------|
| 23 | `HYD_PARAM_FLOW_TO_PUMP_SPEED_GAIN` | rpm/(L/min)，有限且 > 0 | 初始化为 20，读回生效增益 |
| 24 | `HYD_PARAM_PUMP_SPEED_LIMIT` | rpm，有限且 ≥ 0 | 初始化为 1800，读回生效最高转速 |
| 28 | `HYD_PARAM_PUMP_DISPLACEMENT` | mL/rev，有限且 > 0 | 初始 0，读回已写排量 |
| 29 | `HYD_PARAM_PUMP_VOLUMETRIC_EFF` | 无量纲，有限且在 (0, 1] | 初始 0，读回已写效率 |
| 30 | `HYD_PARAM_PUMP_MAX_SPEED` | rpm，有限且 > 0 | 初始 0，读回已写最高转速 |

- 物理标定写齐并可推导出有限且为正的增益和流量时生效。增益为 `1000 / (排量 × 容积效率)`，泵能力 `Q泵 = 最高转速 × 排量 × 容积效率 / 1000`（L/min）。物理标定未齐时，`Q泵 = 生效最高转速 / 生效增益`。有效物理标定优先，此时 23/24 返回推导值，写入会被拒绝。
- 用 `EXECUTE` 上升沿逐项写入并检查 `DONE`。写入仅在轴处于 `IDLE`、`READY`、`DONE` 或 `ABORTED`，且无活动段、停机过程或待执行命令时接受。软复位保留已写标定。可用 `HYD_ReadParameter` 核对生效值。
- 多轴共泵时，各轴使用同一台泵的标定值。控制器从各指令的 `AXISID` 读取对应轴的标定，泵速仍由现有共泵规则仲裁。

---

### 4.2 HYD_SETAXISFEEDBACK — 设置轴反馈数据

将外部传感器反馈数据写入运动控制 FB 实例，每个周期必须调用。

**接口定义**

| 参数 | 类型 | 方向 | 说明 |
|------|------|------|------|
| `EN` | BOOL | IN | 使能 |
| `ENO` | BOOL | OUT | 使能输出 |
| `ENABLE` | BOOL | IN | 反馈使能，`TRUE`=写入反馈数据 |
| `AXISID` | SINT | IN | 轴 ID（由 CREATEMOTION 分配） |
| `ACT_POSITION` | REAL | IN | 实际位置 |
| `ACT_VELOCITY` | REAL | IN | 实际速度 |
| `ACT_FLOW` | REAL | IN | 实际流量 |
| `ACT_PRESSURE` | REAL | IN | 实际压力 |
| `TIMESTAMP` | REAL | IN | 时间戳 |
| `BUSY` | BOOL | OUT | 处理中 |
| `DONE` | BOOL | OUT | 写入完成 |
| `ERROR` | BOOL | OUT | 错误标志 |
| `ERRORID` | WORD | OUT | 错误码 |

**调用示例**

```pascal
fbSetFeedback(EN := TRUE,
              ENABLE := TRUE,
              AXISID := axisId,
              ACT_POSITION := encoder_pos,
              ACT_VELOCITY := encoder_vel,
              ACT_FLOW := flow_sensor,
              ACT_PRESSURE := pressure_transducer,
              TIMESTAMP := system_time);
```

**注意事项**
- 实际部署中每个 PLC 扫描周期必须调用，否则时间戳不更新将触发诊断告警
- 仿真模式下（`USE_SIMULATION=TRUE`），此 FB 可不调用，Publish 阶段自动闭合反馈环

---

### 4.3 HYD_GETPUMPREQUEST — 获取泵速输出

读取当前周期的泵速控制输出，写入伺服泵驱动器。

**接口定义**

| 参数 | 类型 | 方向 | 说明 |
|------|------|------|------|
| `EN` | BOOL | IN | 使能 |
| `ENO` | BOOL | OUT | 使能输出 |
| `ENABLE` | BOOL | IN | 读取使能 |
| `STRATEGY` | SINT | IN | 读取策略（预留） |
| `PUMPSPEED` | REAL | OUT | 泵速输出值（非负） |
| `BUSY` | BOOL | OUT | 处理中 |
| `DONE` | BOOL | OUT | 读取完成 |
| `ERROR` | BOOL | OUT | 错误标志 |
| `ERRORID` | WORD | OUT | 错误码 |

**调用示例**

```pascal
fbGetPump(EN := TRUE,
          ENABLE := TRUE,
          STRATEGY := 0);

IF fbGetPump.DONE THEN
    servo_pump_command := fbGetPump.PUMPSPEED;  // 写入伺服驱动器
END_IF
```

**注意事项**
- `PUMPSPEED` 为非负值，方向由阀控逻辑在工艺层处理
- 故障或空闲状态下输出 0.0（安全零输出）

---

### 4.4 HYD_MOVEPROFILE — 配方驱动的多段运动控制

PLCopen 风格的配方运动 FB，支持从 `MOTION` 字段自动构建单段配方，也支持预加载多段配方。

**接口定义**

| 参数 | 类型 | 方向 | 说明 |
|------|------|------|------|
| `EN` | BOOL | IN | 使能 |
| `ENO` | BOOL | OUT | 使能输出 |
| `EXECUTE` | BOOL | IN | 上升沿触发运动启动 |
| `MOTION` | HYD_AXISMOTION | IN/OUT | 双向运动数据通道 |
| `AXISID` | SINT | IN | 轴 ID |
| `BUFFERMODE` | INT | IN | 缓冲模式（0=ABORT, 1=BUFFER） |
| `ACTIVE` | BOOL | OUT | 运动激活中 |
| `BUSY` | BOOL | OUT | 功能块忙碌 |
| `DONE` | BOOL | OUT | 运动完成 |
| `ERROR` | BOOL | OUT | 错误标志 |
| `ERRORID` | WORD | OUT | 错误码 |

**调用示例 — 单段合模运动**

```pascal
fbMoveProfile(EN := TRUE,
              EXECUTE := startClamp,
              AXISID := axisId,
              BUFFERMODE := 0,  // ABORT模式
              MOTION := (SEGMENTTAG := 0,   // CLAMPING
                         PLANNER := 0,       // 位置规划
                         MODE := 0,          // 位置控制
                         ENDCONDITION := 0,  // 到位置结束
                         DIRECTION := 1,     // 伸出(合模)
                         SETPOSITION := 100.0,
                         SETVELOCITY := 50.0,
                         SETPRESSURE := 0.0,
                         ACCELERATION := 100.0,
                         DECELERATION := 100.0,
                         DURATION := 0.0,
                         PRESSURERAMPRATE := 0.0,
                         ACTPOSITION := encoder_pos,
                         ACTVELOCITY := encoder_vel,
                         ACTFLOW := flow_val,
                         ACTPRESSURE := press_val,
                         TIMESTAMP := sys_time));

IF fbMoveProfile.DONE THEN
    // 合模到位，切换下一工序
END_IF
```

**信号时序**

```
EXECUTE:  ___/‾‾‾‾‾\___
ACTIVE:   ______/‾‾‾‾‾\____
BUSY:     ______/‾‾‾‾‾‾‾‾‾\______
DONE:     ______________/‾‾‾\___
```

1. `EXECUTE` 上升沿 → 构建/加载配方 → 启动段执行
2. 核心引擎确认激活 → `ACTIVE=TRUE`
3. 段运行中 → `ACTIVE=TRUE, BUSY=TRUE`
4. 段结束条件满足 → `DONE=TRUE, BUSY=FALSE, ACTIVE=FALSE`

**注意事项**
- 若无预加载配方（`RECIPE_SIZE=0`），EXECUTE 上升沿自动从 `MOTION` 输入侧构建单段配方
- `MOTION` 的 `ACT*` 字段作为反馈输入写入 `AXIS_REF`
- `MOTION` 的 `SET*` 字段在执行中作为输出读回当前活动段参数

---

### 4.5 HYD_LOADPROFILE — 预加载配方

预加载多段配方到 FB 实例，不启动执行。

**接口定义**

| 参数 | 类型 | 方向 | 说明 |
|------|------|------|------|
| `EN` | BOOL | IN | 使能 |
| `ENO` | BOOL | OUT | 使能输出 |
| `EXECUTE` | BOOL | IN | 上升沿触发加载 |
| `MOTION` | HYD_AXISMOTION | IN | 配方数据 |
| `AXISID` | SINT | IN | 轴 ID |
| `BUSY` | BOOL | OUT | 加载中 |
| `DONE` | BOOL | OUT | 加载完成 |
| `ERROR` | BOOL | OUT | 错误标志 |
| `ERRORID` | WORD | OUT | 错误码 |

**注意事项**
- 当前版本（V1.0）此 FB 为预留接口，完整多段配方加载功能待后续版本实现
- 单段配方可直接通过 `MOVEPROFILE` 的 EXECUTE 自动构建

---

### 4.6 HYD_MOVEABSOLUTE — 绝对位置运动

Direct 模式下的绝对位置定位，自动构建位置控制段并启动执行。

**接口定义**

| 参数 | 类型 | 方向 | 说明 |
|------|------|------|------|
| `EN` | BOOL | IN | 使能 |
| `ENO` | BOOL | OUT | 使能输出 |
| `EXECUTE` | BOOL | IN | 上升沿触发定位 |
| `AXISID` | SINT | IN | 轴 ID |
| `CONTINUOUSUPDATE` | BOOL | IN | 运行中更新参数（预留） |
| `POSITION` | REAL | IN | 目标绝对位置 |
| `VELOCITY` | REAL | IN | 最大速度 |
| `ACCELERATION` | REAL | IN | 加速度 |
| `DECELERATION` | REAL | IN | 减速度 |
| `JERK` | REAL | IN | 加加速度（预留） |
| `DIRECTION` | SINT | IN | 方向：正=伸出，负=缩回，0=自动 |
| `BUFFERMODE` | INT | IN | 缓冲模式 |
| `DONE` | BOOL | OUT | 到达目标位置 |
| `BUSY` | BOOL | OUT | 运动中 |
| `ACTIVE` | BOOL | OUT | 运动激活 |
| `COMMANDABORTED` | BOOL | OUT | 命令被新命令取代 |
| `ERROR` | BOOL | OUT | 错误标志 |
| `ERRORID` | WORD | OUT | 错误码 |

**调用示例 — 注射前进到位**

```pascal
fbMoveAbs(EN := TRUE,
          EXECUTE := injectStart,
          AXISID := axisId,
          POSITION := 200.0,     // 目标位置 200mm
          VELOCITY := 80.0,      // 最大速度 80mm/s
          ACCELERATION := 200.0, // 加速度 200mm/s²
          DECELERATION := 200.0,
          JERK := 0.0,
          DIRECTION := 1,        // 伸出
          BUFFERMODE := 0,       // ABORT
          CONTINUOUSUPDATE := FALSE);

IF fbMoveAbs.DONE THEN
    // 到位，切换保压
END_IF
```

**调用示例 — 同轴两段 blend，第三段在第一段完成后接续**

```pascal
VAR
    fbMoveAbs1 : HYD_MOVEABSOLUTE;
    fbMoveAbs2 : HYD_MOVEABSOLUTE;
    fbMoveAbs3 : HYD_MOVEABSOLUTE;
    seg1Req    : BOOL;
    seg2Req    : BOOL;
    seg3Req    : BOOL;
    seg2Issued : BOOL;
    seg3Issued : BOOL;
END_VAR

(* 下面的触发条件使用上一扫描末可见的输出；
   每个扫描周期固定调用顺序：FB1 -> FB2 -> FB3 -> Publish *)

IF injectStart THEN
    seg1Req := TRUE;   // FB1 上升沿
END_IF;

IF fbMoveAbs1.ACTIVE AND NOT seg2Issued THEN
    seg2Req := TRUE;   // FB2 上升沿
    seg2Issued := TRUE;
END_IF;

(* 第3段不能在 FB2 置位后立刻跟着置 TRUE。
   必须等 FB1.DONE=TRUE 且 FB2.ACTIVE=TRUE，再给 FB3 上升沿。 *)
IF fbMoveAbs1.DONE AND fbMoveAbs2.ACTIVE AND NOT seg3Issued THEN
    seg3Req := TRUE;   // FB3 上升沿
    seg3Issued := TRUE;
END_IF;

fbMoveAbs1(EN := TRUE,
           EXECUTE := seg1Req,
           AXISID := axisId,
           POSITION := 100.0,
           VELOCITY := 5.0,
           ACCELERATION := 50.0,
           DECELERATION := 50.0,
           DIRECTION := 1,
           BUFFERMODE := 0,       // ABORT
           CONTINUOUSUPDATE := FALSE);

fbMoveAbs2(EN := TRUE,
           EXECUTE := seg2Req,
           AXISID := axisId,
           POSITION := 200.0,
           VELOCITY := 20.0,
           ACCELERATION := 50.0,
           DECELERATION := 50.0,
           DIRECTION := 1,
           BUFFERMODE := 5,       // BLENDING_HIGH
           CONTINUOUSUPDATE := FALSE);

fbMoveAbs3(EN := TRUE,
           EXECUTE := seg3Req,
           AXISID := axisId,
           POSITION := 300.0,
           VELOCITY := 8.0,
           ACCELERATION := 50.0,
           DECELERATION := 50.0,
           DIRECTION := 1,
           BUFFERMODE := 4,       // BLENDING_NEXT
           CONTINUOUSUPDATE := FALSE);

(* 观察到终态后，再把 EXECUTE 拉低，清除 DONE / ERROR / COMMANDABORTED *)
IF fbMoveAbs1.DONE OR fbMoveAbs1.ERROR OR fbMoveAbs1.COMMANDABORTED THEN
    seg1Req := FALSE;
END_IF;
IF fbMoveAbs2.DONE OR fbMoveAbs2.ERROR OR fbMoveAbs2.COMMANDABORTED THEN
    seg2Req := FALSE;
END_IF;
IF fbMoveAbs3.DONE OR fbMoveAbs3.ERROR OR fbMoveAbs3.COMMANDABORTED THEN
    seg3Req := FALSE;
END_IF;
```

**多段 blend 时序说明**

1. 同轴 `HYD_MOVEABSOLUTE` 的 Direct 队列只有两级：`1` 个当前执行段 + `1` 个待执行段。开启 blend 时，`FB2` 只是占用待执行段，不会立刻变成 `ACTIVE=TRUE`。
2. `FB2` 被接受后的可见状态是 `BUSY=TRUE, ACTIVE=FALSE`；只有 `Publish()` 内部完成 `FB1 -> FB2` 切换后，下一次调用 `fbMoveAbs2()` 时才会看到 `ACTIVE=TRUE`。
3. 如果在 `FB1` 尚未完成、且 `FB2` 已占用待执行段时，又给 `FB3` 一个新的 `EXECUTE` 上升沿，`FB3` 会在提交当扫报错：`ERROR=TRUE`、`ERRORID=BUFFER_FULL`、`BUSY=FALSE`、`ACTIVE=FALSE`。它不会自动排队等待第三段。
4. 若第三段需要继续执行，必须等第一段完成。对 blend 链而言，这里的“第一段完成”是 `FB1.DONE=TRUE` 且 `FB2.ACTIVE=TRUE` 的切换点，不必等 `FB2` 结束；此时待执行段已经释放，`FB3` 才能作为新的 pending 命令被接受。
5. 如果 `FB3` 之前已经因为 `BUFFER_FULL` 被拒绝，必须先把 `FB3.EXECUTE` 拉低一次清除错误，再在上一步的时机重新给 `FB3` 上升沿；仅保持 `EXECUTE=TRUE` 不会自动重试。

**信号时序**

```
EXECUTE:        ___/‾‾‾\___
ACTIVE:         ______/‾‾‾‾‾‾\____
BUSY:           ______/‾‾‾‾‾‾‾‾‾\______
DONE:           ______________/‾‾\___
COMMANDABORTED: ________________ (若被取代则置TRUE)
```

**注意事项**
- 内部自动构建位置控制段：`MODE=POSITION`, `ENDCONDITION=POSITION`
- `POSITION` 到达容差默认 0.1mm，超时保护默认 30s
- `DIRECTION` 映射：正值→`EXTEND`，负值→`RETRACT`，零→`AUTO`
- `BUFFERMODE` 支持 `0..5`：`0=ABORT`，`1=BUFFER`，`2=BLENDING_LOW`，`3=BLENDING_PREVIOUS`，`4=BLENDING_NEXT`，`5=BLENDING_HIGH`
- blend 当前仅对同轴、方向兼容、有限位移的 `MoveAbsolute -> MoveAbsolute` 切换生效
- `DONE` / `ERROR` / `COMMANDABORTED` 在 `EXECUTE=TRUE` 时保持，需通过对应 FB 自身的 `EXECUTE` 下降沿清除
- 被新命令取代时 `COMMANDABORTED=TRUE`

---

### 4.7 HYD_MOVEVELOCITY — 速度运动

Direct 模式下的持续速度运动，运行直到被 Stop 或其他命令取代。

**接口定义**

| 参数 | 类型 | 方向 | 说明 |
|------|------|------|------|
| `EN` | BOOL | IN | 使能 |
| `ENO` | BOOL | OUT | 使能输出 |
| `EXECUTE` | BOOL | IN | 上升沿触发 |
| `AXISID` | SINT | IN | 轴 ID |
| `CONTINUOUSUPDATE` | BOOL | IN | 运行中更新参数（预留） |
| `VELOCITY` | REAL | IN | 目标速度 |
| `ACCELERATION` | REAL | IN | 加速度 |
| `DECELERATION` | REAL | IN | 减速度 |
| `JERK` | REAL | IN | 加加速度（预留） |
| `DIRECTION` | SINT | IN | 方向 |
| `BUFFERMODE` | INT | IN | 缓冲模式 |
| `INVELOCITY` | BOOL | OUT | 已达到目标速度 |
| `BUSY` | BOOL | OUT | 运动中 |
| `ACTIVE` | BOOL | OUT | 运动激活 |
| `COMMANDABORTED` | BOOL | OUT | 命令被取代 |
| `ERROR` | BOOL | OUT | 错误标志 |
| `ERRORID` | WORD | OUT | 错误码 |

**调用示例 — 慢速合模**

```pascal
fbMoveVel(EN := TRUE,
          EXECUTE := slowCloseStart,
          AXISID := axisId,
          VELOCITY := 10.0,      // 10mm/s 慢速
          ACCELERATION := 50.0,
          DECELERATION := 50.0,
          JERK := 0.0,
          DIRECTION := 1,        // 伸出
          BUFFERMODE := 0,
          CONTINUOUSUPDATE := FALSE);

IF fbMoveVel.INVELOCITY THEN
    // 已达目标速度，持续运行
END_IF
```

**注意事项**
- 内部构建速度斜坡段：`MODE=SPEED_RAMP`, `ENDCONDITION=MANUAL`
- 无超时保护（`timeoutLimit=0`），持续运行直到被 Stop 取代
- 不输出 `DONE`，而输出 `INVELOCITY` 表示已达到目标速度

---

### 4.8 HYD_PRESSUREHANDLE — 压力闭环控制

Direct 模式下的压力闭环控制，支持保压和压力斜坡。

**接口定义**

| 参数 | 类型 | 方向 | 说明 |
|------|------|------|------|
| `EN` | BOOL | IN | 使能 |
| `ENO` | BOOL | OUT | 使能输出 |
| `EXECUTE` | BOOL | IN | 上升沿触发 |
| `AXISID` | SINT | IN | 轴 ID |
| `PRESSURE` | REAL | IN | 目标压力 [bar] |
| `PRESSURERAMPRATE` | REAL | IN | 压力目标过渡时间 [ms]，0 使用默认 20 ms |
| `DURATION` | REAL | IN | 持续时间 [s]，0 表示持续到手动停止 |
| `CONTINUOUSUPDATE` | BOOL | IN | 允许更新当前活动命令的参数 |
| `FLOWLIMITPERCENT` | REAL | IN | 压力模式允许的正向流量百分比，PLC 初值 100，有效范围 (0,100] |
| `BUFFERMODE` | INT | IN | 缓冲模式 |
| `INPRESSURE` | BOOL | OUT | 已达到目标压力 |
| `DONE` | BOOL | OUT | 压力段已完成 |
| `BUSY` | BOOL | OUT | 控制中 |
| `ACTIVE` | BOOL | OUT | 控制激活 |
| `COMMANDABORTED` | BOOL | OUT | 命令被取代 |
| `ERROR` | BOOL | OUT | 错误标志 |
| `ERRORID` | WORD | OUT | 错误码 |

**调用示例 — 保压阶段**

```pascal
fbPressHandle(EN := TRUE,
              EXECUTE := holdPressStart,
              AXISID := axisId,
              PRESSURE := 80.0,          // 目标压力 80 bar
              PRESSURERAMPRATE := 50.0,   // 压力目标过渡时间 50 ms
              DURATION := 5.0,            // 保压 5 秒
              FLOWLIMITPERCENT := 25.0,    // 默认泵和默认宏下，正向上限 22.5 L/min
              BUFFERMODE := 0);

IF fbPressHandle.INPRESSURE THEN
    // 压力已达目标值
END_IF
```

**调用示例 — 持续保压（无时间限制）**

```pascal
fbPressHandle(EN := TRUE,
              EXECUTE := holdPressStart,
              AXISID := axisId,
              PRESSURE := 60.0,
              PRESSURERAMPRATE := 30.0,
              DURATION := 0.0,   // 0 = 持续到手动停止
              FLOWLIMITPERCENT := 100.0,
              BUFFERMODE := 0);
```

**注意事项**
- `DURATION > 0` → 时间结束条件，`DURATION = 0` → 手动结束条件
- 默认压力控制器为 PI（Kp=0.55、Ki=0.08）。保压前馈流量取参数 26，默认 0 L/min。
- [hyd_config.h](include/hyd_config.h) 中的 `HYD_PRESSURE_MODE_MAX_FLOW_PERCENT` 默认 100，可在机型构建中覆盖，有效范围 (0,100]。所有压力闭环段共用该模式比例，`Q模式 = Q泵 × (HYD_PRESSURE_MODE_MAX_FLOW_PERCENT / 100)`。
- `PressureHandle` 将 `Q指令 = Q模式 × (FLOWLIMITPERCENT / 100)` 换算为 L/min，写入段的 `maxFlow`。PLC 上的 100 表示用满模式允许流量。手写 C 调用须填入有效值，零初始化的百分比会报 `HYD_DIAG_CODE_COMMAND_NOT_ALLOWED`。模式上限无有效正值时（例如泵速上限为零），指令报 `HYD_DIAG_CODE_RUNTIME_CONFIG_INVALID`。
- 在运行中设置 `CONTINUOUSUPDATE=TRUE` 可用同一公式更新当前活动的 `PressureHandle` 命令。默认泵在默认模式下，20% 对应 18 L/min。改为 1700 rpm、增益 20 时，20% 对应 17 L/min。
- 配方压力段的 `maxFlow` 和 `MoveProfile` 压力段的 `SETFLOW` 仍使用 L/min，正向上限取段的绝对上限与 `Q模式` 的较小值。参数 9（`HYD_PARAM_MAX_FLOW`）继续服务已有运动段。位置和速度段的限压 PI、参数 42（反向卸压泵速）和 Stop 沿用各自的控制规则。

**参数 48 控制高压段内的流量上升时间**

`HYD_PARAM_PRESSURE_FLOW_RISE_TIME` 按轴配置，单位为 ms。建轴默认 0，保持原始压力控制。只允许在轴空闲、无待执行命令时通过现有参数接口写入，检查返回值并读回。软复位保留，重新建轴后需重新配置。PLC 引脚与数据布局不变。直接使用 C 结构的程序须使用配套头文件重新编译。自行调用底层 `HYD_PressureController_PrepareFlowStep` 的程序还需将第六个实参改为每拍流量增量（L/min），并同步填入 `HYD_PressureControllerInput.flowRisePerScan`。通过轴 FB 调用时由库完成换算。

以下是 105 锁模轴的离线验证取值。示例中的 `fbClamp` 是已建轴的 `FB_HydAxis` 实例。在初始化阶段调用一次，运行中无需反复写入。

```iecst
bConfigured := fbClamp.SetParameter(48, 30.0);
```

正值表示压力模式从 0 到 100% 的流量上升时间。固定 1 ms 周期下，单拍增量为 `Q模式 / MAX(1, 参数48)`。单精度取值范围为 0 至 2,097,152 ms，上界用于保证温和恢复时浮点累加仍能推进。非有限、负值和越界写入失败，原值保留。非零 LREAL 若转换成 REAL 后为零也拒绝写入。

仅对已启用模型 PI 和高压推进的手动结束 `PressureHandle` 生效。同一目标曾推进、尚未稳定保压，且段流量和有效上限同时上调时触发。初始建压、目标与上限同时升高、固定上限均保持原入口。降档、制动、卸压及 Stop 保留原优先级。自动和点动采用相同判据，卧式、立式、曲肘和直压均按轴选择。105 在压力模式满量程 1700 rpm 时，30% 提至 40% 需要 3 拍。使用不同泵或负载时需重新验证。

**从旧版迁移**

仅改 PLC 指令时，先计算要保留的旧实际正向上限 `min(旧绝对基数 × 旧指令百分比 / 100, 旧泵能力)`，再计算 `新指令百分比 = 100 × 旧实际正向上限 / Q模式`。如果计算结果大于 100%，当前模式上限无法达到原流量。

机型构建曾定义旧宏 `HYD_PRESSURE_HANDLE_BASE_MAX_FLOW` 时，移除该宏，可将新模式宏设为 `100 × 旧绝对基数 / Q泵`。该比例在 (0,100] 内时，可以在保持泵标定的前提下沿用原指令百分比。记录迁移前后的泵标定、旧基数或新模式宏、指令百分比及正向上限，供现场核对和回退。

| 场景 | 旧基数 / 旧指令 | 新模式 / 新指令 | 正向上限 |
|------|----------------|----------------|----------|
| 横机泵：50 mL/rev、0.95、1700 rpm，能力 80.75 L/min | 100 L/min / 20% | 100% / 约 24.77% | 约 20 L/min |
| 同一横机，旧机型定制基数 | 40.375 L/min / 40% | 50% / 40% | 16.15 L/min |
| 同一横机，新模式宏设为 50% | 100 L/min / 60% | 50% / 需要约 148.61% | 原 60 L/min 无法达到，模式最多 40.375 L/min |
| 泵能力为 120 L/min，保留新默认值 | 100 L/min / 100% | 100% / 100% | 从 100 升为 120 L/min |
| 同一 120 L/min 泵，保留原上限 | 100 L/min / 100% | 100% / 约 83.33% | 约 100 L/min |

---

### 4.9 HYD_STOP — 停止运动

中止当前运动，使轴减速停止。

**接口定义**

| 参数 | 类型 | 方向 | 说明 |
|------|------|------|------|
| `EN` | BOOL | IN | 使能 |
| `ENO` | BOOL | OUT | 使能输出 |
| `EXECUTE` | BOOL | IN | 上升沿触发停止 |
| `AXISID` | SINT | IN | 轴 ID |
| `DECELERATION` | REAL | IN | 减速度（预留） |
| `DONE` | BOOL | OUT | 停止完成 |
| `BUSY` | BOOL | OUT | 减速中 |
| `COMMANDABORTED` | BOOL | OUT | （此 FB 不使用） |
| `ERROR` | BOOL | OUT | 错误标志 |
| `ERRORID` | WORD | OUT | 错误码 |

**调用示例**

```pascal
fbStop(EN := TRUE,
       EXECUTE := emergencyStop,
       AXISID := axisId,
       DECELERATION := 500.0);

IF fbStop.DONE THEN
    // 轴已安全停止
END_IF
```

**注意事项**
- 内部调用 `Abort()`，立即中止当前运动段
- `DONE=TRUE` 表示轴已完全停止

---

### 4.10 HYD_RESET — 故障复位

清除故障状态，将 FB 恢复到就绪/空闲状态。

**接口定义**

| 参数 | 类型 | 方向 | 说明 |
|------|------|------|------|
| `EN` | BOOL | IN | 使能 |
| `ENO` | BOOL | OUT | 使能输出 |
| `EXECUTE` | BOOL | IN | 上升沿触发复位 |
| `AXISID` | SINT | IN | 轴 ID |
| `DONE` | BOOL | OUT | 复位完成 |
| `BUSY` | BOOL | OUT | 复位中 |
| `ERROR` | BOOL | OUT | 错误标志 |
| `ERRORID` | WORD | OUT | 错误码 |

**调用示例**

```pascal
fbReset(EN := TRUE,
        EXECUTE := resetButton,
        AXISID := axisId);

IF fbReset.DONE THEN
    // 故障已清除，可重新启动
END_IF
```

**注意事项**
- 软复位：清除运行状态、活动段、故障/诊断状态，保留配方、增益配置和诊断判据设置
- 复位后 FB 返回 `READY`（有配方/直接段时）或 `IDLE`

---

### 4.11 HYD_READSTATUS — 读取控制器状态

读取指定轴的当前控制器状态。

启用编译选项 `HYD_ENABLE_FLOW_DIAGNOSTIC_TELEMETRY=1` 时，`MAXFLOW` 为最近一次更新该诊断的控制周期计算的泵硬件流量能力（L/min）。默认构建禁用该遥测，始终返回 0。压力段的正向上限按第 4.8 节的模式和指令公式计算。

**接口定义**

| 参数 | 类型 | 方向 | 说明 |
|------|------|------|------|
| `EN` | BOOL | IN | 使能 |
| `ENO` | BOOL | OUT | 使能输出 |
| `ENABLE` | BOOL | IN | 读取使能 |
| `AXISID` | SINT | IN | 轴 ID |
| `VALID` | BOOL | OUT | 数据有效 |
| `BUSY` | BOOL | OUT | 读取中 |
| `ERROR` | BOOL | OUT | 错误标志 |
| `ERRORID` | WORD | OUT | 错误码 |
| `STATE` | UINT | OUT | 控制器状态值（参见2.2节状态枚举） |
| `PRESSURECONTROLLERAPPLIED` | INT | OUT | 当前生效的压力控制器类型（参见压力控制器枚举） |
| `MAXFLOW` | REAL | OUT | 最近更新的泵硬件流量能力 [L/min]，默认构建输出 0 |

压力控制器枚举值：`NONE=0`、`P=1`、`PI=2`、`PID=3`、`RBF_PID=4`、`RBF_PI=5`。
通过 `HYD_WriteParameter` 设置 `PARAMETERNUMBER=25`（`HYD_PARAM_PRESSURE_CONTROLLER_TYPE`）选择算法；新值在下一次压力命令执行沿生效，当前活动压力段不会热切换。

---

### 4.12 HYD_READERROR — 读取错误信息

使能且轴已分配时，`VALID=TRUE`。禁用或无效轴清除有效位及返回值。故障时 `ERROR=TRUE`，`ERRORID` 返回故障码。

参数 48 启用且已发生高压段内提档时，稳定保压或恢复预算耗尽后，如果目标压力减实测压力连续 100 拍大于 5 bar 且大于段压力容差，当前主诊断为欠压时返回 `VALID=TRUE`、`ERROR=FALSE`、`ERRORID=15`（`HYD_DIAG_CODE_UNDER_PRESSURE`）。监测时应读取 `ERRORID`，只检查 `ERROR` 会漏掉该告警。既有降额和故障优先。压力恢复、卸压、暂停、改目标或停止会中断连续计数。

该告警不会强制停止持压或宣告达压。`FB_HydAxis` 当前没有将该告警接入整机报警，工艺层应使用锁模轴的实际 ID 读取 `HYD_ReadError`，按整机条件执行欠压报警、超时与失败退出。

**接口定义**

| 参数 | 类型 | 方向 | 说明 |
|------|------|------|------|
| `EN` | BOOL | IN | 使能 |
| `ENO` | BOOL | OUT | 使能输出 |
| `ENABLE` | BOOL | IN | 读取使能 |
| `AXISID` | SINT | IN | 轴 ID |
| `VALID` | BOOL | OUT | 数据有效 |
| `BUSY` | BOOL | OUT | 读取中 |
| `ERROR` | BOOL | OUT | 错误标志 |
| `ERRORID` | WORD | OUT | 当前错误码 |

---

### 4.13 HYD_READSIMFEEDBACK — 读取仿真反馈

读取内部仿真器的物理反馈数据（仅仿真模式可用）。

**接口定义**

| 参数 | 类型 | 方向 | 说明 |
|------|------|------|------|
| `EN` | BOOL | IN | 使能 |
| `ENO` | BOOL | OUT | 使能输出 |
| `ENABLE` | BOOL | IN | 读取使能 |
| `AXISID` | SINT | IN | 轴 ID |
| `VALID` | BOOL | OUT | 数据有效 |
| `BUSY` | BOOL | OUT | 读取中 |
| `ERROR` | BOOL | OUT | 错误标志 |
| `ERRORID` | WORD | OUT | 错误码 |
| `POSITION` | REAL | OUT | 仿真位置 |
| `VELOCITY` | REAL | OUT | 仿真速度 |
| `FLOW` | REAL | OUT | 仿真流量 |
| `PRESSURE` | REAL | OUT | 仿真压力 |

---

### 4.14 HYD_READDEBUG — 读取八通道调试变量

读取液压库内部通过 `HYD_Debug_SetValue(index, value)` 写入的全局调试值。
该接口不绑定轴号，八个通道的具体含义由开发人员在液压库内部约定。

**核心写入接口**

```c
HYD_BOOL HYD_Debug_SetValue(HYD_UINT8 index, float value);
```

- `index` 使用 0..7；越界调用返回 `FALSE`，不会修改已有值。
- 每次调用只更新一个通道；不保存历史、不提供时间戳，也不保证八个值来自同一时刻。
- `__HydMotion_framework_Init()` 会将八个通道清零。
- 该函数应在同一控制任务内调用；当前实现不提供中断或多线程同步。

**IEC 接口定义**

| 参数 | 类型 | 方向 | 说明 |
|------|------|------|------|
| `EN` | BOOL | IN | 使能 |
| `ENO` | BOOL | OUT | 使能输出 |
| `ENABLE` | BOOL | IN | 读取使能 |
| `VALID` | BOOL | OUT | 使能时为 TRUE |
| `BUSY` | BOOL | OUT | 始终为 FALSE |
| `ERROR` | BOOL | OUT | 调试读取接口错误标志，正常为 FALSE |
| `ERRORID` | WORD | OUT | 正常为 `HYD_DIAG_CODE_NONE` |
| `VALUE0`…`VALUE7` | REAL | OUT | 八个当前调试值 |

当 `ENABLE=FALSE` 时，`VALUE0`…`VALUE7` 清零且 `VALID=FALSE`；重新使能后输出库中保存的最新值。

**典型调用**

```c
/* 液压算法内部：按约定把中间变量写入通道 0 和 1 */
HYD_Debug_SetValue(0U, pressureError);
HYD_Debug_SetValue(1U, controllerOutput);

/* PLC 周期内：调用 HYD_READDEBUG，读取 VALUE0..VALUE7 */
```

---

## 5. 典型注塑周期调用流程

### 5.1 完整注塑周期（Direct 模式）

```pascal
// ═══════════════════════════════════════
// 阶段0: 初始化（PLC启动时执行一次）
// ═══════════════════════════════════════
__HydMotion_framework_Init();

fbCreateMotion(EN := TRUE, USE_RECIPE := FALSE,
               FLOW_TO_PUMPSPEED := 20.0, PUMPSPEED_LIMIT := 1800.0,
               USE_SIMULATION := FALSE);
// 获取 axisId

// ═══════════════════════════════════════
// 阶段1: 每周期必调用
// ═══════════════════════════════════════
__HydMotion_framework_Retrieve();

fbSetFeedback(EN := TRUE, ENABLE := TRUE, AXISID := axisId,
              ACT_POSITION := ..., ACT_VELOCITY := ...,
              ACT_FLOW := ..., ACT_PRESSURE := ..., TIMESTAMP := ...);

// ═══════════════════════════════════════
// 阶段2: 工艺控制（状态机）
// ═══════════════════════════════════════
CASE step OF
  0: // 快速合模
     fbMoveAbs(EXECUTE := TRUE, POSITION := 100.0, VELOCITY := 80.0, ...);
     IF fbMoveAbs.DONE THEN step := 1; END_IF

  1: // 慢速合模（低压保护）
     fbMoveVel(EXECUTE := TRUE, VELOCITY := 10.0, DIRECTION := 1, ...);
     // 检测到模具接触信号后:
     IF moldTouch THEN step := 2; END_IF

  2: // 高压锁模
     fbPressHandle(EXECUTE := TRUE, PRESSURE := 120.0,
                   PRESSURERAMPRATE := 100.0, DURATION := 0,
                   FLOWLIMITPERCENT := 100.0, ...);  // 默认泵和默认宏下，上限 90 L/min
     IF fbPressHandle.INPRESSURE THEN step := 3; END_IF

  3: // 注射
     fbMoveAbs(EXECUTE := TRUE, POSITION := 200.0, VELOCITY := 100.0,
               DIRECTION := 1, ...);
     IF fbMoveAbs.DONE THEN step := 4; END_IF

  4: // 保压
     fbPressHandle(EXECUTE := TRUE, PRESSURE := 80.0,
                   PRESSURERAMPRATE := 50.0, DURATION := 5.0,
                   FLOWLIMITPERCENT := 25.0, ...);  // 默认泵和默认宏下，上限 22.5 L/min
     IF fbPressHandle.DONE THEN step := 5; END_IF

  5: // 开模
     fbMoveAbs(EXECUTE := TRUE, POSITION := 0.0, VELOCITY := 60.0,
               DIRECTION := -1, ...);
     IF fbMoveAbs.DONE THEN step := 6; END_IF

  6: // 顶出
     fbMoveAbs(EXECUTE := TRUE, POSITION := 50.0, VELOCITY := 30.0,
               DIRECTION := 1, ...);
     IF fbMoveAbs.DONE THEN step := 0; END_IF  // 循环
END_CASE

// ═══════════════════════════════════════
// 阶段3: 输出泵速
// ═══════════════════════════════════════
fbGetPump(EN := TRUE, ENABLE := TRUE, STRATEGY := 0);
servo_output := fbGetPump.PUMPSPEED;

__HydMotion_framework_Publish();
```

### 5.2 Recipe 模式（配方驱动多段运动）

```pascal
// 创建时选择 Recipe 模式
fbCreateMotion(USE_RECIPE := TRUE, ...);

// 使用 MoveProfile 按段执行
fbMoveProfile(EXECUTE := segStart,
              AXISID := axisId,
              BUFFERMODE := 0,
              MOTION := (SEGMENTTAG := 0, MODE := 0, ...));
```

---

## 6. 命令仲裁与所有权机制

### 6.1 两阶段所有权模型

| 阶段 | 条件 | 说明 |
|------|------|------|
| PENDING | `_PENDING=TRUE` | EXECUTE 上升沿后等待核心引擎确认 |
| OWNED | `_EXEC_ID != 0` | 持有 executionId，与核心 FB 比对确认活跃性 |

### 6.2 仲裁规则

- **Recipe/Direct 互斥**：`MoveProfile`（Recipe模式）与 `MoveAbsolute`/`MoveVelocity`/`PressureHandle`（Direct模式）不能同时活跃
- **新命令取代旧命令**：`BUFFERMODE=ABORT(0)` 时新命令可接管正在执行的旧命令
- **被接管输出**：旧命令的 `COMMANDABORTED=TRUE, BUSY=FALSE`

### 6.3 状态转换矩阵

| 命令 | 允许的起始状态 |
|------|---------------|
| START | IDLE / READY / SEGMENT_COMPLETE / DONE / ABORTED |
| NEXT | SEGMENT_COMPLETE |
| HOLD | STARTING / RUNNING |
| RESUME | HOLD |
| ABORT | STARTING / RUNNING / SEGMENT_COMPLETE / HOLD |
| ACK | DISABLED / IDLE / READY / SEGMENT_COMPLETE / HOLD / DONE / ABORTED |
| RESET | 任意状态 |

---

## 7. 错误码参考

| 错误码 | 常量名 | 说明 |
|--------|--------|------|
| 0 | `HYD_DIAG_CODE_NONE` | 无错误。 |
| 1 | `HYD_DIAG_CODE_RECIPE_EMPTY` | 配方为空；重新加载有效配方。 |
| 2 | `HYD_DIAG_CODE_RECIPE_TOO_LARGE` | 配方段数超过 `HYD_MAX_SEGMENTS`。 |
| 3 | `HYD_DIAG_CODE_SEGMENT_INVALID` | 配方段参数无效；检查位置、速度、压力及限值参数。 |
| 4 | `HYD_DIAG_CODE_RUNTIME_CONFIG_INVALID` | 运行时配置无效；控制器进入停止保护，修正配置后复位。 |
| 5 | `HYD_DIAG_CODE_START_CONTEXT_INVALID` | 启动上下文无效（轴引用、轴 ID 或当前状态不满足启动条件）。 |
| 6 | `HYD_DIAG_CODE_COMMAND_NOT_ALLOWED` | 当前状态不允许执行该命令；检查状态机和命令时序。 |
| 7 | `HYD_DIAG_CODE_NO_RECIPE` | 未加载配方，无法执行配方运动。 |
| 8 | `HYD_DIAG_CODE_NO_DIRECT_SEGMENT` | 未配置可执行的直接段。 |
| 9 | `HYD_DIAG_CODE_SEGMENT_INDEX_OUT_OF_RANGE` | 请求的段索引超出配方范围。 |
| 10 | `HYD_DIAG_CODE_SEGMENT_NOT_COMPLETED` | 前置段尚未完成，不能切换或执行后续段。 |
| 11 | `HYD_DIAG_CODE_RECIPE_ALREADY_FINISHED` | 配方已执行完毕；重新装载或复位后才能开始新的执行周期。 |
| 12 | `HYD_DIAG_CODE_ABORTED` | 调用方主动中止当前执行。 |
| 13 | `HYD_DIAG_CODE_TIMEOUT` | 段执行超过超时限制；停止当前运动并按配置重启段或复位。 |
| 14 | `HYD_DIAG_CODE_OVER_PRESSURE` | 实测压力超过段压力容差上限；执行降额保护。 |
| 15 | `HYD_DIAG_CODE_UNDER_PRESSURE` | 实测压力低于段压力容差下限；检查压力建立和工艺参数。 |
| 16 | `HYD_DIAG_CODE_FLOW_DEVIATION` | 实测流量偏离参考值；执行流量降额或检查泵/阀反馈。 |
| 17 | `HYD_DIAG_CODE_POSITION_DEVIATION` | 实测位置偏离目标位置。 |
| 18 | `HYD_DIAG_CODE_VELOCITY_DEVIATION` | 实测速度偏离参考速度。 |
| 19 | `HYD_DIAG_CODE_SENSOR_FAULT` | 轴反馈无效；停止运动并检查传感器及反馈时间戳。 |
| 20 | `HYD_DIAG_CODE_TIMESTAMP_ROLLBACK` | 轴时间戳倒退；停止运动并检查时基或反馈数据。 |
| 21 | `HYD_DIAG_CODE_PRESSURE_CEILING_EXCEEDED` | 实测压力首次超过段软压力上限；启动降额保护。 |
| 22 | `HYD_DIAG_CODE_PRESSURE_CEILING_VIOLATED` | 压力持续超过软上限并达到升级条件；故障停机。 |
| 23 | `HYD_DIAG_CODE_OVER_PRESSURE_LIMIT` | 达到最大压力限制；比例降低流量，属于警告状态。 |
| 24 | `HYD_DIAG_CODE_OVER_PRESSURE_LIMIT_FAULT` | 持续违反最大压力限制；故障停机。 |
| 25 | `HYD_DIAG_CODE_SOFT_LIMIT_REACHED` | 到达位置软限位边界；比例降低流量，属于警告状态。 |
| 26 | `HYD_DIAG_CODE_SOFT_LIMIT_VIOLATED` | 超出位置软限位；故障停机。 |
| 27 | `HYD_DIAG_CODE_PUMP_DIRECTION_CONFLICT` | 同一油泵的活动轴请求相反方向；接口报告冲突，需由 PLC 决定降级或中止。 |
| 28 | `HYD_DIAG_CODE_INTERNAL_ERROR` | 控制器内部错误；停止运动并复位控制器。 |
| 29 | `HYD_DIAG_CODE_BUFFER_FULL` | 命令缓冲区已满；已有待执行/缓冲段，当前命令被拒绝。 |
| 30 | `HYD_DIAG_CODE_MECHANISM_TYPE_INVALID` | 机构类型无效；仅支持直接机构或五点曲肘机构。 |
| 31 | `HYD_DIAG_CODE_MECHANISM_POOL_EXHAUSTED` | 五点曲肘机构实例池已耗尽；释放实例或减少并发轴数量。 |
| 32 | `HYD_DIAG_CODE_MECHANISM_VALIDATION_BUSY` | 五点曲肘机构校验工作区忙；等待当前校验事务完成。 |
| 33 | `HYD_DIAG_CODE_MECHANISM_CONFIG_BUSY` | 轴处于活动状态时禁止修改机构配置。 |
| 34 | `HYD_DIAG_CODE_MECHANISM_CONFIG_INVALID` | 五点曲肘机构几何配置无效；检查杆长、固定三角形和分支参数。 |
| 35 | `HYD_DIAG_CODE_KINEMATICS_POSITION_OUT_OF_RANGE` | 模板位置超出已校验的运动学范围；故障停机。 |
| 36 | `HYD_DIAG_CODE_KINEMATICS_RUNTIME_INVALID` | 循环执行期间五点曲肘运动学计算失败；故障停机并复位。 |

说明：上述数值是 `HYD_DiagnosticCode` 的实际枚举值，`ERRORID`（WORD）按此值输出。警告/信息类诊断通常通过诊断数据或专用输出报告，不一定使运动功能块的 `ERROR` 置位；故障类诊断会触发停止或复位保护。完整定义参见 [common_types.h](include/common_types.h#L159-L195)，诊断等级、来源、恢复方式和保护动作参见 `src/diagnostics.c`。

---

## 8. 平台配置要点

| 配置项 | 默认值 | 说明 |
|--------|--------|------|
| `HYD_MAX_SEGMENTS` | 16 | 最大配方段数 |
| `HYD_MAX_AXIS_MOTION` | — | 最大轴实例数（FB池大小） |
| `HYD_REAL_PRECISION_FLOAT` | 1 | 实数精度（1=float, 0=double） |
| `HYD_ENABLE_PRESSURE_LOOP_TELEMETRY` | 1 | 压力环遥测开关 |
| `HYD_ENABLE_PROTECTION` | 1 | 保护功能开关 |
| `dfCycleTime` | 0.001s | 默认扫描周期 |

> 参见 [hyd_config.h](include/hyd_config.h#L1-L320)

---

## 9. 版本历史

| 版本 | 日期 | 说明 |
|------|------|------|
| V1.0 | 2026-06 | 初始版本，覆盖全部 13 个 IEC 功能块接口 |
| V1.1 | 2026-10 | 增加全局八通道调试变量写入接口和 `HYD_READDEBUG` 功能块 |

---

如需进一步了解命令仲裁细节、诊断系统架构或嵌入式部署流程，建议继续阅读：

- [IEC61131-3 适配层](8-iec61131-3-adapter-layer) — 适配层整体架构与数据流
- [指令仲裁与 FB 池](9-command-arbitration-and-fb-pool) — 多实例仲裁与所有权追踪细节
- [配方与直接模式](14-recipe-vs-direct-mode) — 两种运动模式的完整对比
- [执行周期与数据流](22-execution-cycle-and-data-flow) — 框架 Retrieve/Publish 调用时机
