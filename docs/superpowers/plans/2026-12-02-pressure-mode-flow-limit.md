# 压力模式流量限幅修改计划

> 已按用户指定的 subagent 模式完成实施和独立评审。默认 100% 构建与 50% 覆盖构建各通过 66 项 CTest，PLC 接口布局检查通过。本次验证为软件回归。

**目标**　以实际生效的油泵能力为基准计算压力模式正向流量上限。用户已确认 `HYD_PRESSURE_MODE_MAX_FLOW_PERCENT` 默认值为 **100**。

**设计**　建轴和写参数负责描述泵。编译期宏限定压力模式最多可用多少泵流量，PLC 指令限定本次压力段最多使用多少模式流量。百分比在入口换算，压力控制器、配方和泵输出继续使用 L/min。

**技术栈**　C99、IEC 61131-3 功能块、PLCopen XML、CMake、CTest。

**设计依据**　2026-12-02 本次评审确认的双层百分比方案和默认值。以下公式、参数规则和验收表供实施时直接使用。

## 参数与单位

| 参数 | 设置入口 | 语义 |
|---|---|---|
| 泵能力 `Q泵`，L/min | 每轴已有建轴输入或泵标定参数 | 物理标定齐全时，`最高转速[rpm] × 排量[mL/rev] × 容积效率 / 1000`。其余情况按生效的 `最高转速 / 流量转泵速增益[rpm/(L/min)]` 计算。 |
| `HYD_PRESSURE_MODE_MAX_FLOW_PERCENT` | `include/hyd_config.h`，可由机型构建覆盖 | 默认 **100%**，有效范围 `(0,100]`。`Q模式 = Q泵 × (宏 / 100)`。同一库构建中的所有压力闭环段使用这个正向上限。 |
| `HYD_PRESSUREHANDLE.FLOWLIMITPERCENT` | PLC 每次压力指令，支持 `CONTINUOUSUPDATE` | 默认 **100%**，有效范围 `(0,100]`。`Q指令 = Q模式 × (FLOWLIMITPERCENT / 100)`，写入段的 `maxFlow`。 |
| 配方和 `MoveProfile` 的压力段 `maxFlow` | 已有段输入，L/min | 有效正向上限取 `min(段的绝对上限, Q模式)`。`PressureHandle` 走同一个核心上限判断，其段上限已经换算为 L/min。 |

参数 9 `HYD_PARAM_MAX_FLOW` 服务已有运动段，参数 42 服务反向卸压。位置和速度段的限压 PI 也有自己的输出语义。新的百分比只约束 `HYD_MODE_PRESSURE_CLOSED_LOOP` 的正向流量。多轴共泵沿用按 `AXISID` 读取标定、按现有规则仲裁泵速的模型。同一台泵的各轴应使用相同的硬件标定。

### 验收数值

| 使用场景 | Q泵 (L/min) | 模式 % | 指令 % | 允许正向流量 (L/min) |
|---|---:|---:|---:|---:|
| 库和 PLC 建轴默认值，1800 rpm、20 rpm/(L/min) | 90 | 100 | 100 | 90 |
| 同一默认泵 | 90 | 100 | 20 | 18 |
| 建轴传入 1700 rpm、增益 20 | 85 | 100 | 20 | 17 |
| 横机现用 50 mL/rev、效率 0.95、1700 rpm | 80.75 | 100 | 20 | 16.15 |
| 同一横机，机型覆盖宏 | 80.75 | 50 | 100 | 40.375 |
| 同一横机，机型覆盖宏 | 80.75 | 50 | 40 | 16.15 |

## 任务一　统一建轴、写参数、读回和软复位所用的泵配置

**文件**　[初始化与参数读写](../../../src/motion_control.c)、[建轴和 IEC 参数接口](../../../src/motion_interface.c)、[泵参数有效性](../../../include/common_types.h)、[轴内部接口](../../../include/motion_control.h)、[启动校验](../../../src/motion_validator.c)。回归使用 [泵标定测试](../../../tests/test_pump_cylinder_config.c)、[IEC 参数测试](../../../tests/test_parameter_iec.c) 和 [参数读写测试](../../../tests/test_parameter_access.c)。

- [x] 先加建轴回归。经 `__mcl_cmd_CreateMotion` 传入增益 20、转速 1700。通过参数 23/24 读回应为 20/1700，调用 `HYD_MotionControlFB_SoftReset` 后再读一次。当前创建仅更新运行字段，参数 24 会读回 1800。用这个失败定位修复。

  ```c
  HYD_REAL value;
  ASSERT_TRUE(HYD_MotionControlFB_ReadParameter(fb, HYD_PARAM_PUMP_SPEED_LIMIT, &value),
              "created pump speed should be readable");
  ASSERT_FLOAT_EQ(value, 1700.0f, 0.001f, "read back the created speed limit");
  HYD_MotionControlFB_SoftReset(fb);
  ASSERT_FLOAT_EQ(fb->PUMP_SPEED_LIMIT, 1700.0f, 0.001f, "soft reset retains pump calibration");
  ```

- [x] 令 `initializeCreatedAxis` 将建轴输入同时写入运行字段和参数 23/24 的持久字段。库初始化与 PLC 未连接输入沿用 20 和 1800，检查 XML 初始值与 C 默认值一致。继续支持直接使用 C 轴对象的调用者，软复位保存其实际使用的建轴增益、转速和物理配置，消除现有的两次覆盖恢复。有效增益配显式 0 rpm 表示零能力，不能恢复为 1800 rpm。
- [x] 明确手写 C 调用和 PLC 调用的缺省约定。PLC 未连接引脚由 XML 初值赋值。手写 C 调用中，两个建轴泵输入同时为零表示沿用库初始化的 20/1800；有效增益配零转速仍表示禁用泵输出。对其余组合用现有 `HYD_PumpConverter_ValidateConfig` 检查，非有限值、增益 ≤0 或转速 <0 报 `HYD_DIAG_CODE_RUNTIME_CONFIG_INVALID`，失败时释放本次创建的预留资源。在直接轴和肘杆轴通过同一初始化路径测试“全零输入取默认”与“20/0 输出为零”两种情况。
- [x] 物理参数 28（排量）、29（容积效率）、30（额定最高转速）分别接受有限正数，其中效率还须 ≤1。三项完整且可导出有限、正的增益和流量后生效。第一次标定期间暂存已写字段，采用建轴配置直到最后一项成功。每次写先校验候选值再提交，失败保留该次写入前的值。已有完整配置时，单项合法改写按已有另外两项立即生效。这是三个独立的参数写操作。
- [x] 把选取增益和转速的现有重复分支合并为一个只读查询，在 `motion_control.h` 声明，在 `motion_control.c` 实现。分支以完整物理配置为先，回退读取已有运行字段。启动校验、压力控制、泵转换、最终限幅、反向转速换算和参数 23/24 读回均使用同一选择规则。复用 `HYD_PumpConfig_GetFlowToSpeedGain`、`HYD_PumpConfig_GetSpeedLimit` 和 `HYD_GetPumpFlowLimit`。派生流量按需计算，避免增加一个可被写入的硬件流量参数。

  ```c
  void HYD_MotionControlFB_GetEffectivePumpConfig(const HYD_MotionControlFB *fb,
                                                  HYD_REAL *gain,
                                                  HYD_REAL *speedLimit);
  /* Q泵 = speedLimit / gain；gain 和 speedLimit 为上述查询返回的同一组值。 */
  ```

- [x] 为 23/24/28/29/30 共用一个写入条件。轴处于 IDLE、READY、DONE 或 ABORTED，且 `STATE.active`、`_isStopping`、`_directPendingValid` 均为假、`_pendingCommand == HYD_CMD_NONE`，才允许标定。物理配置生效前，23 接受有限正增益，24 接受有限非负转速，两者写入要同步持久值和运行值。物理配置生效后，写 23/24 返回失败，读 23/24 返回物理配置导出的实际值。IEC 沿用现有 `WriteParameter` 失败响应。此状态检查仅用于这五个泵标定编号。
- [x] 用两种实际写入顺序回归，即 PLC 的 28→30→29 和 C 测试的 28→29→30。对 50、0.95、1700，前两次写后仍使用建轴值，三项齐全后 23/24 读回约 21.05263 和 1700。再测非法效率、NaN、混写 23/24、运行或排队期间写入、软复位。断言失败写入前后有效配置相同。
- [x] 配置、构建并运行任务一测试，先记录新增用例的失败，再确认修复后通过。单独提交泵配置一致性修改。

  ```sh
  cmake --preset unixgcc
  cmake --build --preset unixgcc
  ctest --test-dir out/build/unixgcc -R '^test_(parameter_access|parameter_iec|pump_cylinder_config)$' --output-on-failure
  ```

## 任务二　将压力正向上限接入指令、配方及最终输出

**文件**　[编译配置](../../../include/hyd_config.h)、[建段和在线更新](../../../src/motion_interface.c)、[核心压力输出](../../../src/motion_control.c)、[共享查询声明](../../../include/motion_control.h)。回归使用 [IEC 参数测试](../../../tests/test_parameter_iec.c)、[在线更新测试](../../../tests/test_motion_interface_unit.c) 和 [段切换测试](../../../tests/test_mode_switch_bumpless.c)。

- [x] 先修改依赖旧绝对宏的断言。默认泵下，指令 25% 给出 22.5 L/min，1% 给出 0.9 L/min；把参数 9 写成 37 后，两个结果仍应相同。40 rpm、增益 20 的低能力用例在指令 100% 时，活动段上限与实际正向输出均为 2 L/min。在线更新测试当前辅助函数使用 3000 rpm、增益 1.2，25% 的独立期望值是 625 L/min（宏 100%）；将测试期望按各自夹具计算。用默认和 50% 两种构建分别断言活动段、`DIRECT_SEGMENT` 与实际输出。

  上述四个值均对应默认宏。50% 构建下同一组夹具分别应得到 11.25、0.45、1、312.5 L/min。期望值从测试给定的泵参数计算；独立的验收表用于校对两个构建。
- [x] 在 `hyd_config.h` 用新宏替换旧绝对值。项目仍从构建命令传入旧宏时给出迁移编译错误，避免把定制的 L/min 上限静默丢掉。新宏支持有效的整数或小数百分比。

  ```c
  #ifdef HYD_PRESSURE_HANDLE_BASE_MAX_FLOW
  #error "Migrate the old L/min limit to HYD_PRESSURE_MODE_MAX_FLOW_PERCENT"
  #endif
  #ifndef HYD_PRESSURE_MODE_MAX_FLOW_PERCENT
  #define HYD_PRESSURE_MODE_MAX_FLOW_PERCENT 100.0f
  #endif
  ```

- [x] 增加一个按轴返回 `Q模式` 的只读函数，供 IEC 和核心复用。对于空轴、非有限或越界宏、无有效正向能力、非有限或下溢为零的结果，返回零。压力段启动校验拒绝零模式能力并返回 `HYD_DIAG_CODE_RUNTIME_CONFIG_INVALID`。不能沿用现有“泵流量等于零就取段上限”的处理。位置和速度模式沿用各自的启动规则。

  ```c
  HYD_REAL HYD_MotionControlFB_GetPressureModeMaxFlow(const HYD_MotionControlFB *fb);
  /* 在 motion_control.c 内复用 HYD_GetPumpFlowLimit(fb)。 */
  ```

- [x] 给 `resolvePressureHandleFlowLimit` 增加 `const HYD_MotionControlFB *fb` 入参。启动和 `applyPressureHandleLiveUpdate` 都传入所属轴。先校验指令百分比，再算 `Q模式 × (requestedPercent / 100.0f)`。非法百分比沿用 `HYD_DIAG_CODE_COMMAND_NOT_ALLOWED`；零或无效泵能力返回 `HYD_DIAG_CODE_RUNTIME_CONFIG_INVALID`。成功后才写输出参数。非法在线更新保留上一次有效段，`CONTINUOUSUPDATE=FALSE` 的指令在下次执行时采样。
- [x] 将核心 `HYD_ResolvePressureOutputMax` 调整为 `min(segment->maxFlow, Q模式)`。已有调用点覆盖段接管、压力参考轨迹和压力控制器正向输出，前馈同样须服从该上限。`PressureHandle` 已在入口乘过指令百分比，核心这里只取较小值。对直接 C 段、配方和 `MoveProfile`，继续把段 `maxFlow` 或 `SETFLOW` 解读为 L/min。验证参数 42 的反向卸压、压力 Stop 当拍归零，以及 `ReadStatus.MAXFLOW` 报告完整硬件能力。
- [x] 增加一条换向回归。上一拍正转速高于新压力上限，本拍调低百分比且请求反向卸压；检查换向减速后发布的正向泵速也服从新上限。若 `HYD_PumpConverter_ApplySlewLimit` 带回的正向命令超限，在压力路径发布前按同一有效正向上限钳制，并从钳制后的 L/min 同步 rpm。测试同时确认当拍不会跨零反转，负向命令仍采用已有卸压边界。
- [x] 在 50% 宏的构建下验证普通绝对流量压力段。默认泵上分别输入 `maxFlow=60` 和 `maxFlow=15`，预期有效上限分别为 **45** 和 **15** L/min。在同一构建下，横机 `PressureHandle` 输入 40% 须得到 **16.15** L/min。这个用例能同时发现漏乘和重复乘宏。设置足够的压力误差使正向请求饱和，既检查上限，也检查能达到上限；使用浮点容差 0.001 L/min。针对性构建通过后提交压力限幅修改。

  ```sh
  cmake --build --preset unixgcc
  ctest --test-dir out/build/unixgcc -R '^test_(parameter_iec|motion_interface_unit|mode_switch_bumpless|pressure_stop_output|pressure_zero_dump)$' --output-on-failure
  cmake --preset unixgcc -B out/build/pressure-cap-50 -DCMAKE_C_FLAGS="-g -O0 -Wall -DHYD_PRESSURE_MODE_MAX_FLOW_PERCENT=50.0f"
  cmake --build out/build/pressure-cap-50 --target test_parameter_iec test_motion_interface_unit test_mode_switch_bumpless
  ctest --test-dir out/build/pressure-cap-50 -R '^test_(parameter_iec|motion_interface_unit|mode_switch_bumpless)$' --output-on-failure
  ```

## 任务三　更新 PLC 参数说明和迁移示例，运行全套回归

**文件**　[IEC 头文件](../../../include/motion_interface.h)、[PLCopen XML](../../../pousHydMotion.xml)、[IEC 使用手册](<../../../HydMotion_IEC_接口使用文档 V1.1.MD>)。核对 [PLC 默认值测试](../../../tests/test_interface_layout_consistency.py) 及 [横机配置调用](../../../iec/FB_HydAxis.st)。

- [x] 更新 `PressureHandle`、`CreateMotion`、泵参数 23/24/28/29/30 的单位、默认值、优先级和写入时机。说明 PLC `FLOWLIMITPERCENT=100` 表示用满模式允许的流量；`ReadStatus.MAXFLOW` 读的是泵硬件能力。保留 PLC 功能块布局、参数编号和 `FLOWLIMITPERCENT` 的 XML 初始值 100。
- [x] 手册给出两种迁移。仅迁移 PLC 指令时，用 `新指令百分比 = 100 × 希望保留的旧实际正向流量 / Q模式`；旧实际流量取旧绝对基数乘旧指令百分比后的数值与硬件能力中的较小值。横机、默认新宏下，旧 20 L/min 对应新 **24.77%**。若结果超过 100%，该模式上限无法达到原流量，应在迁移表中标明。若机型以前定制了旧基数，例如在 80.75 L/min 的泵上定为 40.375 L/min，可将新宏设为 **50%**，此时原指令百分比可沿用。记录旧、新两组设置，便于现场核对和回退。

  也要标出容量大于旧基数的机型。例如 120 L/min 的泵，旧基数 100 L/min、旧指令 100% 时上限为 100 L/min；新宏和新指令都用默认值时，上限升为 120 L/min。要保留原上限，可在默认新宏下将该指令调至约 83.33%。
- [x] 在默认构建跑全套 CTest。确认默认宏、50% 覆盖、配置读回和软复位、正向限幅、反向卸压、Stop、位置/速度段和接口布局都有验证记录。以上三个任务通过后提交接口说明和迁移示例。

  ```sh
  cmake --build --preset unixgcc
  ctest --test-dir out/build/unixgcc --output-on-failure
  git diff --check
  rg -n 'HYD_PRESSURE_HANDLE_BASE_MAX_FLOW|100 L/min base' include src tests pousHydMotion.xml 'HydMotion_IEC_接口使用文档 V1.1.MD'
  ```

末项检索允许旧宏出现在编译迁移提示及手册的旧配置示例中。现行计算、测试期望和 PLC 接口说明应使用新的百分比语义。
