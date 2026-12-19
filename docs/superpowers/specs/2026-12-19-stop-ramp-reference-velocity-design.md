# Stop 减速斜坡的参考速度（参数 49）设计

2026-12-19。基线 `feature/rbf-pid-industrialization`（HEAD `1c389f8`）。状态：已实现（参数 49 默认关闭），待上机验证。
已按独立评审修订一轮（评审指出的问题见 §8）。

## 0. 一句话

Stop 斜坡的减速度不再由段速度（曲肘百分比模式下是 700 mm/s 占位值）决定，改为由
**参考速度 V_ref = min(段速度, 参数 49, 当前位置与方向下泵满流量可达的模板速度)** 决定；
位置段的距离约束按**剩余目标距离和终点速度**缩短斜坡，使到达目标时指令速度不超过该段终点速度；
结果再以参数 49 = 0 的旧斜坡为下限。只在 Stop 内生效，运行段不变。

## 1. 背景与证据

- 1218 点动实测（`docs/2026-12-18-clamp-jog-stop-analysis.md`）：12-17 版 39 次位置停车，泵目标
  9～68 ms 归零，回退中位数 1.67 mm、最大 3.71 mm；12-07 版 46 次均为 400 ms，回退 0.05 / 0.12 mm。
  四版本离线回放把差异定位到 `f820f39`：Stop 斜坡时长 = `t_dec × |v0| / segment->maxVelocity`，
  而 105 曲肘百分比模式传给 `MoveContinuousAbsolute` 的段速度是占位值 700 mm/s，等效规划减速度
  1750 mm/s²。
- 12-10 点动（`docs/2026-12-14-clamp-jog-smooth-stop-spec.md`）是同一原因：按 `500 ms × v0 / 700`
  推算的归零时刻 213 / 103 / 19 ms 与实测一致。
- 002 泵目标归零时的模板剩余速度与回退的对应：≤30 mm/s 的 9 次回退均 ≤0.38 mm；≥50 mm/s 的
  27 次回退均 ≥1 mm。泵目标归零后模板还要 22～97 ms 才到最小位置，即模板速度比泵目标滞后约
  45 ms。**真正决定回退的是撤流时的剩余速度，即减速度 × 滞后。**
- 1208 开模的防拖尾需求（`2026-12-09-low-speed-stop-decel-scaling-design.md`）：到位后规划速度
  ≈1 mm/s，不应再等 200 ms 才撤完约 3.7 rpm。该需求保留。

## 2. 目标、非目标与约束

**目标**

1. 正常点动松键时撤流平缓：减速度由轴实际可达速度决定。
2. 保留极低速 Stop 的快速归零。
3. 位置段 Stop 不越过段目标：到达目标时的速度不超过该段终点速度（不比参数 49 = 0 更急的前提下）。
4. 参数 49 = 0 时逐拍行为与今天完全相同，可随时回退。

**非目标**

- 不改运行段：速度、加速、升档、流量百分比上限、`VELOCITY = 700` 全部不变。
- 不改压力段 Stop、Stop 完成判据、Stop 超时看门狗、Abort / 急停的优先级与命令归属。
- 不改"单拍速度过零即报停稳"的完成判据，另作一项。
- 不区分点动与自动。

**约束**

- 工艺层不知道是否点动，液压库不加点动标志；只能使用通用物理量（位置、方向、速度、目标、终点速度）。
- 曲肘与直压共用同一段代码。
- 纯 C99、`HYD_` 前缀、无 malloc；调参型阈值放 `include/hyd_config.h`。
- 每轴 FB 尺寸预算：见 §6，须经用户批准后调整。

**为什么限速只能放在 Stop 里**：自动合模与点动下发的是同一种指令（`MoveContinuousAbsolute`、
30% 升 100%、目标 30 mm 或 298 mm），12-09 自动记录中 100% 档实测峰值 519.5 mm/s。库和工艺层都
分不出点动，运行中加任何速度上限或放缓升档都会拖慢自动合模。12-09 自动合模只在空闲态有 Stop 沿，
运动中没有发过 Stop；自动开模到位后的 Stop 规划速度只剩约 1 mm/s。

## 3. 方案取舍

| 方案 | 结论 |
|---|---|
| **A 参考速度 + 距离约束（选定）** | 减速度全程一致；只改 Stop；极低速仍快速归零 |
| B 按段流量百分比作分母 | 100 档时减速度仍约 1200 mm/s²，剩余速度约 50～60 mm/s，升档后的点动很可能仍回退；放弃 |
| C A 与 B 取小 | 近模保区被拉长，收益不明显；放弃 |
| 运行中限速 / 升档限速 | 拖慢自动合模，且无法识别点动；排除 |
| 全局恢复固定 400 ms | 重新引入低速拖尾；仅作离线对照 |

## 4. 设计

### 4.1 参数 49

- `HYD_PARAM_STOP_REFERENCE_VELOCITY = 49`，单位 mm/s（模板速度），默认 0。
- 0 = 关闭，Stop 斜坡逐拍同今天。核心库只接受有限且 ≥ 0 的值；仅空闲可写
  （`HYD_CanWriteIdleCalibration`），与参数 48 同类。读回原值。
- `motion_interface.c` 的 `WriteParameter` 对参数 49 做 LREAL 可表示性检查：
  `value >= 0.0 && (value == 0.0 || (HYD_REAL)value > 0.0f)`。与参数 48 的检查同形，但不设上限
  （48 的上限 `HYD_MAX_PRESSURE_FLOW_RISE_TIME_MS` 是该参数自身的量程）。
- `FB_HydAxis`：初始化第 0 步，`iMechBaseClass = 1` 且 `stHydAxisRef.rMaxSpeed > 0` 时
  `SetParameter(49, stHydAxisRef.rMaxSpeed)`。现场 105 锁模轴该字段为 140 mm/s（用户 2026-12-19 确认）。
  直压轴本轮不写。写失败不报警（与该 FB 现有 `SetParameter` 调用一致），靠上机记录里的斜坡时长
  核对是否生效（§7.4）。

### 4.2 Stop 入口锁存

新增两个 FB 字段，在所有清零 `_stopStartVel` 的位置（Stop 完成、Abort、Init、Reset）同步清零：

- `HYD_BOOL _stopRampLatched`：本次 Stop 是否使用锁存斜坡。
- `HYD_TIME _stopRampSeconds`：锁存的斜坡时长（秒），入口算一次，运行中不再重算。

**位置。** `HYD_CMD_STOP` 分支（`src/motion_control.c` 约 2477 行）现在的顺序是：改写
`_directOwnerKind` → `HYD_ClearContinuousAbsoluteContext()` → 置 `_isStopping` / `_stopStartTime`
→ 赋值 `_stopStartVel`。因此：

1. 在 `HYD_ClearContinuousAbsoluteContext()` **之前**，只把上下文的 `valid` 和
   `crossingVelocity` 读到局部变量（此后上下文已被清空，`_directOwnerKind` 也已改成 STOP）。
2. 在 `_stopStartVel` 赋值**之后**计算并锁存。`segment` 取 `fb->_activeSegment`。

**算法。** 任何一步不满足就**不锁存**（`_stopRampLatched = FALSE`），运行分支走今天的公式。

```
latched = FALSE; T = 0
if (param49 > 0 且 mode 为 POSITION 或 SPEED_RAMP):
    stopMs = _stopDeceleration > 0 ? _stopDeceleration
           : (segment.maxDeceleration > 0 ? segment.maxDeceleration : segment.maxAcceleration)
    Tdec   = HYD_MotionTimeMsToSeconds(stopMs)      /* 秒；时间未配置时为归一化后的 100 ms */
    v0     = |_stopStartVel|
    Vref   = |segment.maxVelocity|                   /* 仅当有限且 > 0 */
    Vref   = min(Vref, param49)
    dir    = HYD_ResolveVelocityGainDirection(fb, segment)
    if HYD_MotionControlFB_ResolveMaxTemplateVelocity(fb, x, x, dir, &mech, …) 且 mech > 0:
        Vref = min(Vref, mech)                       /* x = AXIS_REF.position；查询失败忽略该项 */
    if Vref > 0 且 Tdec > 0 且 isfinite(v0):
        T = HYD_ResolveStopRampSeconds(v0, Vref, Tdec)      /* Tdec × v0 / Vref，上限 Tdec */
        if mode == POSITION 且 segment.endCondition == HYD_END_POSITION:
            s_rem = HYD_ProjectOnDriveDirection(fb, segment.targetPosition − AXIS_REF.position)
            v0_d  = HYD_ProjectOnDriveDirection(fb, _stopStartVel)
            v_end = ctxValid ? clamp(|ctxCrossing|, 0, |segment.maxVelocity|) : 0
            if s_rem > 0 且 v0_d > v_end:                    /* 只约束"正向目标运动" */
                s_avail = s_rem − v0_d × τ                   /* τ = _params.responseDelayMs × 0.001 */
                if s_avail <= 0:  T = 0                      /* 随后被下限抬到旧斜坡 */
                else:
                    a_dist = (v0_d² − v_end²) / (2 × s_avail)
                    if a_dist > Vref / Tdec:  T = min(T, v0_d / a_dist)
        T = max(T, HYD_ResolveStopRampSeconds(v0, |segment.maxVelocity|, Tdec))   /* 下限：不比参数 49 = 0 更急（用户 2026-12-19） */
        if isfinite(T) 且 T >= 0:  latched = TRUE; _stopRampSeconds = T
_stopRampLatched = latched
```

**各项含义**

- `v0 ≥ V_ref` 时 `T = T_dec`（高速不缩短，与 12-07 版相同）；`v0 < V_ref` 时按比例缩短。
- 机构项：曲肘得到当前位置速比下泵满流量的模板速度；直压得到该方向油缸面积下泵满流量的速度。
  直压轴的段速度本来不超过 `rMaxSpeed`，机构项通常不改变结果。
- 距离约束：Stop 的指令斜坡在到达目标时不超过该段终点速度，即不越过段目标（§2 目标 3）。
  `v_end` 用**上下文里已存的** `crossingVelocity`（规划器每拍消费的就是这个值），不是
  重新调用 `HYD_ResolveContinuousAbsoluteCrossingVelocity()`。百分比模式保持流量到目标点时，
  该值等于段速度（700 占位值），`v0_d > v_end` 不成立，约束不生效：此时目标点本来就不是停车点。
- 压力段**不锁存**，保持今天的逐拍计算（压力段 Stop 也经过 `_isStopping` 分支，`decelMag` 只用于
  完成判定）。

### 4.3 运行分支

`_isStopping` 分支（`src/motion_control.c` 约 3854 行）：

```
if (fb->_stopRampLatched) {
    /* T <= 0 表示入口判定"当拍撤流"：必须直接给 0，不能让 rate = 0。 */
    decelMag = (fb->_stopRampSeconds > 0.0)
        ? startMag − (startMag / fb->_stopRampSeconds) × stopElapsed
        : 0.0f;
} else {
    /* 今天的三行，原样保留 */
    stopRampSeconds = HYD_ResolveStopRampSeconds(startMag, segment->maxVelocity,
                                                 HYD_MotionTimeMsToSeconds(stopTimeMs));
    rate     = (stopRampSeconds > 0.0) ? startMag / stopRampSeconds : 0.0f;
    decelMag = startMag − rate × stopElapsed;
}
if (decelMag < 0.0f) decelMag = 0.0f;
```

`stopTimeMs` 仍按原样解析，只用于 `HYD_UpdateStopCompletion` 的超时看门狗。

### 4.4 保持不变

`HYD_PrepareMotionStopRequest`、限幅与方向符号、压力段旁路、完成判据、看门狗、Abort / Reset、
`HYD_ResolveStopRampSeconds` 的签名与语义、规划器与流量百分比运行路径。

### 4.5 边界

| 情况 | 行为 |
|---|---|
| 参数 49 = 0 | 不锁存，逐拍同今天 |
| 压力段 | 不锁存，同今天 |
| 段速度 ≤ 0 或非有限 | 不锁存（固定时长，现有回退） |
| `stopMs <= 0`（三处时间都没配） | `HYD_MotionTimeMsToSeconds` 把它归一化为 100 ms，照常锁存（`T_dec` = 100 ms），与今天逐拍公式用的 100 ms 相同 |
| 机构项查询失败（位置超出曲肘区间、机构或增益未配置） | 忽略该项，用其余两项 |
| 方向为 HOLD | 机构项取伸出 / 缩回两者较小值（保守），不算查询失败 |
| `v0 = 0` | `T = 0`，当拍为 0（与今天结果相同） |
| 锁存 `T = 0`（只在 `v0 = 0` 时） | 当拍为 0；**不能**落进 `rate = 0` 的分支。`s_avail ≤ 0` 不再给 0，而取下限（参数 49 = 0 的旧斜坡） |
| `τ = 0` | `s_avail = s_rem` |
| `T` 小于一个控制周期 | 允许（只在旧斜坡本身也小于一个周期时，如极低速 Stop）；本拍或下一拍归零 |
| 速度段（MoveVelocity） | 只有基本斜坡，无距离约束 |
| 速度段以位置结束 | 无距离约束，基本斜坡（比今天长） |
| 位置段但 `endCondition` 不是 `HYD_END_POSITION` | 无距离约束（目标位置不是停车判据） |
| MoveAbsolute 混合（blend）切换点前 Stop | 无连续绝对上下文，按终点速度 0 约束（制动到切换点） |
| 目标已在模板身后（`s_rem ≤ 0`） | 无距离约束，基本斜坡 |
| 规划速度与驱动方向相反（反压卸荷、回弹） | `v0_d ≤ 0`，无距离约束 |
| 急停 | 同一条路径；低速时撤流变长，不超过配置的 100 ms |

## 5. 预期数值（离线估算，仅指令层，未上机）

002 的 39 次停车，参数 49 = 140，`τ` 取现场值 20 ms。终点速度未采集，表中按 0 估算。

| 事件 | 位置 mm | 档位 | v0 mm/s | V_ref | 现状归零 | 本设计 | 现状继续合模 / 回退 | 本设计规划滑行 |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| 6 | 289.00 | 30 | 42.12 | 140 | 25 ms | 120 ms | 4.24 / 1.59 mm | 约 4.6 mm |
| 16 | 207.38 | 100 | 117.64 | 140 | 68 ms | 336 ms | 9.66 / 3.71 mm | 约 26 mm |
| 39 | 7.58 | 100 | 14.29 | 90（机构项） | 9 ms | 64 ms | 0.37 / 0.06 mm | 约 1.2 mm |
| 33 | 34.76 | 100 | 52.79 | 140 | 31 ms | 140 ms（距离约束） | 2.32 / 0.81 mm | 约 4.4 mm |
| 1 | 301.03 | 30 | 40.03 | 140 | 23 ms | 111 ms（距离约束） | 3.39 / 0.53 mm | 约 4.1 mm |
| 2 | 298.11 | 30 | 32.74 | 140 | 19 ms | 19 ms（下限 = 旧斜坡） | 1.45 / 0.08 mm | 约 1.8 mm |

- 第 1、2、33 次的距离约束只在点动的终点速度低于 v0 时成立（零终速）。若点动是"保持流量过点"
  （`crossingVelocity` = 段速度），约束不生效，三次改用基本斜坡：约 114、94、151 ms。
- 规划减速度 350 mm/s²；按实测约 45 ms 滞后，泵目标归零时模板残速约 16 mm/s，落在 002 中
  回退 ≤0.38 mm 的区间。这是估计，需上机确认。
- 1208 开模：参数 49 = 140 时 `T = 200 × 1 / 140 ≈ 1.4 ms`，2 拍归零；参数 49 = 0 时仍是 1 拍。
- 自动合模不受影响；自动开模到位的 Stop 从 1 拍变为 2 拍。
- 140 mm/s 以上松键与 12-07 版一样用满 400 ms，滑行随速度增大：117 mm/s 约 26 mm，
  140 mm/s 约 35 mm，300 mm/s 约 75 mm。运行中不能限速，这是本轮接受的物理上限。

## 6. 影响面

| 文件 | 改动 |
|---|---|
| `include/common_types.h` | 参数枚举 +1；`HYD_MotionFBParams` 字段 +1（4 B） |
| `include/motion_control.h` | FB 字段 +2（`HYD_BOOL` + `HYD_TIME`） |
| `src/motion_control.c` | Stop 入口锁存；运行分支；清零点同步；参数读写与初始化 |
| `src/motion_interface.c` | `WriteParameter` 的 LREAL 可表示性检查 |
| `iec/FB_HydAxis.st` | 第 0 步对曲肘轴写参数 49 |
| `tests/test_stop_ramp_reference.c` | 新增 |
| `CMakeLists.txt` | 新测试的 `add_executable` / `target_link_libraries` / `add_test` 三处 |
| `tests/test_fb_pool_budget.c` | 每轴上限 3312 + 40 → 3312 + 48（用户 2026-12-19 批准） |
| `docs/data_deg/1218-jog-clamp/replay_stop.c` | 改为通过参数 49 设参考速度，段速度保持 700 |
| `docs/2026-12-18-clamp-jog-stop-analysis.md` | 第 4 节按本设计改写 |

**FB 尺寸。** 当前 `HYD_MotionControlFB` 正好 3352 B，等于预算上限 3312 + 40。字段摆放位置影响
增量：放在 `_stopDeceleration` 之后会把后面的 8 字节成员挤出一段填充，实测 3368 B；放在
`_isStopping` 之后（标志位利用现有填充，`HYD_TIME` 放在 `_stopStartTime` 之前）实测 3360 B。
按 3360 B：16 轴共 53,760 B，`.motionAlgoSection` 64,512 B，余 10,752 B。

## 7. 验证

1. **单元测试**（新增 `tests/test_stop_ramp_reference.c`）：
   - 参数 49 读写、空闲限制、非法值；
   - 49 = 0 时逐拍与今天一致；
   - `v0 ≥ V_ref` 用满 `T_dec`；比例缩短；
   - 距离约束三种结果：不生效 / 缩短 / 取下限（参数 49 = 0 的旧斜坡）；
   - `T = 0` 只在 `v0 = 0` 时出现，此时指令当拍为 0，不停留在起始速度；
   - 机构项生效与查询失败；
   - 速度段、压力段、`END_MANUAL` 位置段、反向规划速度均无距离约束；压力段 Stop 仍能正常完成；
   - 1208 防拖尾。
2. **离线回放**：`replay_stop.c` 在 `init_axis()` 与 `StartDirectCommand()` 之间写参数 49
   （仅空闲可写），段速度保持 700。判据：
   - 参数 49 = 0 的逐拍输出与改动前逐字节相同；
   - 参数 49 = 140 的归零拍按公式逐次核对（公式用回放自身的规划速度列），并与 §5 对照。
   §5 的表是按 `v_end = 0` 手工算的估计，回放夹具的上下文用 3 mm/s 占位，两者不必逐拍相等。
3. **回归**：现有 79 项全绿（含调整上限后的 `test_fb_pool_budget`），再加新增用例。
4. **上机**：同起点、同模具、同油温、同初压、同按键脚本，一次只换参数 49。先 30 档短点动，
   再升档前后，再近模保区。记录真实按键、`bFlowPctSeg`、规划速度、段速度、`uiEndSpd`、
   限幅前后流量、两腔压力、实际泵速、阀反馈、Stop Done、模板加速度。
   **本次不加新的调试通道**：锁存的 T 可由记录里的"Stop 到泵目标归零"时长直接读出，
   V_ref = v0 × T_dec / T。先核对斜坡时长是否等于按公式算出的值，以确认参数 49 确实写入。
   分别验收继续合模距离、最大与残留回退、反向速度、再启动冲击。

## 8. 本设计已定的取舍（供审阅）

评审指出并已在本稿修正：

- **`T = 0` 的含义**：锁存路径里 `T <= 0` 必须直接给 `decelMag = 0`。沿用今天的
  `rate = (T > 0) ? … : 0` 会让指令一直停在起始速度直到看门狗超时。
- **压力段**：不锁存。今天压力段 Stop 也走 `_isStopping` 分支，若运行分支无条件读锁存值，
  压力段会永远完成不了。
- **锁存位置**：必须在 `_stopStartVel` 赋值之后；上下文的值必须在清除之前读取。
- **时间单位**：`HYD_ResolveStopRampSeconds` 的第三个参数是秒。
- **终点速度**：用上下文里已存的 `crossingVelocity`，不重新调用解析函数。
- **距离约束的门槛**：只对 `HYD_END_POSITION` 的位置段、且规划速度朝目标运动时生效。

其余取舍：

- 急停不单独区分：它走同一路径，撤流变长但不超过配置的 100 ms。
- 距离约束以参数 49 = 0 的旧斜坡为下限，`s_avail ≤ 0` 时取旧斜坡而不是当拍撤流（用户已确认，见下文第 3 条）。
- 参数 49 本轮只在 `FB_HydAxis` 对曲肘轴写入；库支持直压轴，但直压轴等验证后再启用。
- 滞后 `τ` 用现有参数 35，不新增参数；它也影响自动动作的零终速刹车，不建议为此改它。
  实测滞后约 45 ms，因此距离约束会比实测少留约 1～2 mm 余量。
- 不新增调试通道和 FB 输出（会改动 IEC 布局及其一致性测试）；T 与 V_ref 由现有记录反算。
- 不为参数 49 单独存 V_ref 字段。

**用户已确认**（2026-12-19）：

1. 现场 105 锁模轴的 `stHydAxisRef.rMaxSpeed` = 140 mm/s。`FB_HydAxis` 第 0 步据此写参数 49；
   为 0 时不写，功能关闭。
2. 每轴 FB 预算上限从 3352 B 调到 3360 B。
3. 距离约束以参数 49 = 0 的旧斜坡为下限：`T = max(T, T_dec × min(1, v0 / |段速度|))`，参数 49
   不会让任何一次 Stop 比今天更急。代价：目标附近松键时，指令可能以高于终点速度越过目标，
   但不比今天的版本差。

## 9. 留给实现者

- 锁存函数是否单独成静态函数，以及命名。
- 单元测试的夹具组织方式（可参考 `tests/test_stop_decel_1208_replay.c`）。
- 字段摆放以实测 3360 B 为准；若改动了位置，重新跑 `test_fb_pool_budget` 确认。
