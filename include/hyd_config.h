#ifndef HYD_CONFIG_H
#define HYD_CONFIG_H

/*
 * HDY统一平台配置头文件
 * 
 * 此文件定义了注塑机运动控制库的平台相关配置项，支持不同目标平台的
 * 资源裁剪和性能调优。通过修改这些宏定义，可以适配不同资源约束的
 * 嵌入式平台。
 * 
 * 使用说明：
 * 1. 在编译前，根据目标平台的资源情况调整配置项
 * 2. 对于资源受限的平台，可以适当减小各MAX值
 * 3. 对于高精度应用，可以启用额外的诊断和验证功能
 * 
 * 默认配置适用于大多数嵌入式平台（32位MCU，>64KB RAM，>256KB Flash）
 */

/* ============================================================================
 * 1. 精度配置
 * ============================================================================ */

/* 实数精度配置
 * HYD_REAL_PRECISION_FLOAT  - 使用float（32位，节省RAM，精度较低）
 * HYD_REAL_PRECISION_DOUBLE - 使用double（64位，精度较高，默认）
 */
#define HYD_REAL_PRECISION_FLOAT 1

/* 根据精度配置选择HDY_REAL类型 */
#if HYD_REAL_PRECISION_FLOAT
    #include <float.h>
    typedef float HYD_REAL;
    #define HYD_REAL_EPSILON FLT_EPSILON
#else
    #include <math.h>
    typedef double HYD_REAL;
    #define HYD_REAL_EPSILON DBL_EPSILON
#endif

/* ============================================================================
 * 2. 数组大小限制
 * ============================================================================ */

/* 最大配方段数
 * 默认设计: 16段
 * 当前嵌入式目标: 固定为1段
 * 原因: RAM限制要求将配方缓存压缩为单段，当前平台因此禁用多段配方工作流
 * 行为约束: 超过 HYD_MAX_SEGMENTS 的配方必须被拒绝，不能截断为单段继续执行
 * 影响: RAM占用约 sizeof(HYD_MotionSegment) * HYD_MAX_SEGMENTS 字节
 */
#define HYD_MAX_SEGMENTS 1

/* 段标签最大值
 * 默认: 255 (uint8_t full range)
 * 说明: segmentTag 使用 uint8_t，此配置保留用于向后兼容查询接口
 * 影响: 每个段从 char[16] 降到 1 字节，显著节省 RAM
 */
#define HYD_SEGMENT_TAG_MAX 255

/* 段名称最大长度（已弃用，保留用于配置查询接口兼容性）
 * 新代码应使用 HYD_SEGMENT_TAG_MAX 和 segmentTag 字段
 */
#define HYD_NAME_MAX 16

/* 诊断历史深度（已弃用）
 * 保留此宏仅为向后兼容查询接口 (HYD_ConfigInfo.maxHistoryDepth)。
 * 诊断历史已简化为只保留最近一条快照，不再使用环形缓冲区。
 * 新代码不应依赖此宏。
 */
#define HYD_DIAG_HISTORY_DEPTH 1

/* ============================================================================
 * 3. 功能开关
 * ============================================================================ */

/* 启用诊断历史记录
 * 默认: 启用
 * 裁剪后: 不保存历史快照，仅保留当前诊断
 */
#define HYD_ENABLE_DIAGNOSTIC_HISTORY 1

/* 启用诊断标志位
 * 默认: 启用
 * 裁剪后: 不维护紧凑的标志位集合
 */
#define HYD_ENABLE_DIAGNOSTIC_FLAGS 1

/* 启用压力环遥测
 * 默认: 启用
 * 裁剪后: 不提供压力控制器的内部状态详情
 */
#define HYD_ENABLE_PRESSURE_LOOP_TELEMETRY 1

/* 启用执行参考
 * 默认: 启用
 * 裁剪后: 不记录详细的执行参考值（压力/流量/速度参考）
 */
#define HYD_ENABLE_EXECUTION_REFERENCE 1

/* Detailed flow/kinematics diagnostics are useful for commissioning, but can
 * be compiled out on constrained embedded targets. Core final command flow,
 * pump RPM and limit flags remain available in all builds. */
#ifndef HYD_ENABLE_FLOW_DIAGNOSTIC_TELEMETRY
#define HYD_ENABLE_FLOW_DIAGNOSTIC_TELEMETRY 0
#endif

/* ============================================================================
 * 4. 验证与保护
 * ============================================================================ */

/* 启用配方验证
 * 默认: 启用
 * 裁剪后: 不进行配方完整性验证，提升加载速度但降低安全性
 */
#define HYD_ENABLE_RECIPE_VALIDATION 1

/* 启用运行时配置验证
 * 默认: 启用
 * 裁剪后: 每个周期不验证配置，节省CPU周期
 */
#define HYD_ENABLE_RUNTIME_CONFIG_VALIDATION 1

/* 启用传感器数据验证
 * 默认: 启用
 * 裁剪后: 不检查传感器数据的有效性和时间戳
 */
#define HYD_ENABLE_SENSOR_DATA_VALIDATION 1

/* 启用保护功能
 * 默认: 启用
 * 裁剪后: 不进行过压、低压、超时等保护检查
 */
#define HYD_ENABLE_PROTECTION 1

/* ============================================================================
 * 5. 性能优化
 * ============================================================================ */

/* 启用内联函数优化
 * 默认: 启用
 * 说明: 对高频调用的工具函数使用inline关键字
 */
#define HYD_ENABLE_INLINE_FUNCTIONS 1

/* 启用快速数学函数
 * 默认: 禁用（使用标准库函数以保证精度）
 * 启用后: 使用快速近似函数（如快速平方根），提升速度但降低精度
 */
#define HYD_ENABLE_FAST_MATH 0

/* ============================================================================
 * 6. 调试与测试
 * ============================================================================ */

/* 启用断言检查
 * 默认: 禁用（生产环境）
 * 启用后: 在关键路径插入assert检查，增加安全性但可能影响性能
 */
#define HYD_ENABLE_ASSERT 0

/* 启用统计计数器
 * 默认: 禁用
 * 启用后: 统计函数调用次数、分支预测命中率等，用于性能分析
 */
#define HYD_ENABLE_STATISTICS 0

/* 启用详细日志
 * 默认: 禁用
 * 启用后: 插入调试日志，大幅增加ROM和RAM占用
 */
#define HYD_ENABLE_DEBUG_LOG 0

/* ============================================================================
 * 7. 平台特定配置
 * ============================================================================ */

/* 目标平台类型（用于选择优化策略）
 * HYD_PLATFORM_GENERIC  - 通用平台，使用保守配置
 * HYD_PLATFORM_CORTEX_M - ARM Cortex-M系列MCU
 * HYD_PLATFORM_CORTEX_A - ARM Cortex-A系列处理器
 * HYD_PLATFORM_X86       - x86/x64架构
 */
#define HYD_PLATFORM_GENERIC 1
// #define HYD_PLATFORM_CORTEX_M 0
// #define HYD_PLATFORM_CORTEX_A 0
// #define HYD_PLATFORM_X86 0

/* 字节对齐配置
 * 根据平台选择合适的对齐方式，优化访问性能
 */
#if defined(HYD_PLATFORM_CORTEX_M) || defined(HYD_PLATFORM_CORTEX_A)
    #define HYD_ALIGNMENT 4
#elif defined(HYD_PLATFORM_X86)
    #define HYD_ALIGNMENT 8
#else
    #define HYD_ALIGNMENT 4
#endif

/* ============================================================================
 * 8. 时间配置
 * ============================================================================ */

/* 时间基类型
 * 使用HDY_REAL表示时间（秒），提供高精度
 */
typedef HYD_REAL HYD_TIME;

/* 时间精度
 * 定义时间比较的容差值，用于浮点时间比较
 */
#define HYD_TIME_EPSILON 1e-6  /* 1微秒 */

/* ============================================================================
 * 9. 资源统计
 * ============================================================================ */

/* 启用资源使用统计
 * 默认: 禁用
 * 启用后: 统计栈使用、堆使用、最大调用深度等
 */
#define HYD_ENABLE_RESOURCE_STATISTICS 0

/* 启用内存池
 * 默认: 禁用
 * 启用后: 使用静态内存池替代动态分配，增强确定性
 */
#define HYD_ENABLE_MEMORY_POOL 0

/* ============================================================================
 * 10. 编译器特定配置
 * ============================================================================ */

/* 强制内联（如果编译器支持） */
#if HYD_ENABLE_INLINE_FUNCTIONS
    #define HYD_FORCE_INLINE static inline __attribute__((always_inline))
#else
    #define HYD_FORCE_INLINE static
#endif

/* 可能未使用标记（避免编译器警告） */
#define HYD_UNUSED __attribute__((unused))

/* 弱别名（用于默认实现） */
#define HYD_WEAK __attribute__((weak))

/* ============================================================================
 * 11. 版本信息
 * ============================================================================ */

/* 库版本号 */
#define HYD_VERSION_MAJOR 1
#define HYD_VERSION_MINOR 1
#define HYD_VERSION_PATCH 0
#define HYD_VERSION_STRING "1.1.0"

/* Public state/PLC function-block layouts changed in 1.1.0. Consumers must
 * rebuild all objects against the headers shipped with the static library.
 * ABI 3 (2026-11-18): the HYD_MoveContinuousAbsolute IEC layout gained
 * PUMPFLOWPERCENT; PLC projects must be regenerated from the new
 * pousHydMotion.xml.
 * ABI 4 (2026-12-07): command ownership adds core state and fields to the
 * HYD_MoveContinuousAbsolute, HYD_Stop, and HYD_ReadStatus IEC layouts.
 * Regenerate PLC code using the matching pousHydMotion.xml. */
#define HYD_ABI_VERSION 4

/* 构建时间戳 */
#ifdef HYD_VERSION_BUILD_TIME
    #undef HYD_VERSION_BUILD_TIME
#endif
#define HYD_VERSION_BUILD_TIME __DATE__ " " __TIME__

/* ============================================================================
 * 12. 配置验证
 * ============================================================================ */

/* 编译时验证配置的合理性 */
#if HYD_MAX_SEGMENTS < 1
    #error "HYD_MAX_SEGMENTS must be at least 1"
#endif

/* HYD_DIAG_HISTORY_DEPTH validation removed — depth is no longer used at
 * compile time.  The value 1 is kept for config-export compatibility only. */

/* ============================================================================
 * 13. 兼容性配置
 * ============================================================================ */

/* 向后兼容的宏定义（用于代码迁移） */
#ifndef HYD_REAL_PRECISION_FLOAT
    #define HYD_REAL_PRECISION_FLOAT 0
#endif

#ifndef HYD_REAL_PRECISION_DOUBLE
    #define HYD_REAL_PRECISION_DOUBLE 1
#endif

/* ============================================================================
 * 14. 内部宏定义
 * ============================================================================ */

/* 条件编译辅助宏 */
#if HYD_ENABLE_DIAGNOSTIC_FLAGS
    #define HYD_DIAG_FLAGS_VAR(type) type
#else
    #define HYD_DIAG_FLAGS_VAR(type) /* 空定义，不分配空间 */
#endif

/* 断言宏 */
#if HYD_ENABLE_ASSERT
    #include <assert.h>
    #define HYD_ASSERT(expr) assert(expr)
#else
    #define HYD_ASSERT(expr) ((void)(0))
#endif

/* ============================================================================
 * 14B. 内部数值阈值（Internal Numerical Thresholds）
 *
 * 本节集中了原先散落在 src/ 各 .c 文件中的"调参型"浮点常量——这些常量是
 * 工业整定参数，可能因平台、采样频率或工艺要求调整，集中后便于
 * 一处修改、整体生效。
 *
 * 注意：本节不包含"数学不变量"（如 0.5 二分、1.0 归一化、2.0 倍乘）；
 * 那些应当保留在源码上下文中以保证算法可读性。
 * ============================================================================ */

/* --- 五点式肘杆机构验证默认值（src/toggle_kinematics.c） --- */

#ifndef HYD_TOGGLE_RADICAND_TOLERANCE_FACTOR
    #define HYD_TOGGLE_RADICAND_TOLERANCE_FACTOR (32.0f * HYD_REAL_EPSILON)
#endif

#ifndef HYD_TOGGLE_MIN_NORMALIZED_MAIN_JACOBIAN
    #define HYD_TOGGLE_MIN_NORMALIZED_MAIN_JACOBIAN 0.02f
#endif

#ifndef HYD_TOGGLE_MIN_DRIVE_PROJECTION_RATIO
    #define HYD_TOGGLE_MIN_DRIVE_PROJECTION_RATIO 0.02f
#endif

#ifndef HYD_TOGGLE_MIN_ABS_VELOCITY_RATIO
    #define HYD_TOGGLE_MIN_ABS_VELOCITY_RATIO 0.01f
#endif

#ifndef HYD_TOGGLE_MAX_ABS_VELOCITY_RATIO
    #define HYD_TOGGLE_MAX_ABS_VELOCITY_RATIO 20.0f
#endif

#ifndef HYD_TOGGLE_GEOMETRY_MARGIN_MM
    #define HYD_TOGGLE_GEOMETRY_MARGIN_MM 0.5f
#endif

/* --- 停车减速完成阈值（src/motion_control.c stopping-branch） --- */

/* 当 commanded deceleration ramp 输出幅值 (decelMag) 跌破该阈值，
 * 且实测速度同时跌破 HYD_THRESH_STOP_VEL_DONE_MAG 时，判定停车完成。
 * 单位：L/min（与 plannerOutput.targetFlow / decelMag 同维度）。
 * 原值：motion_control.c:1824 `0.001f`。 */
#define HYD_THRESH_STOP_DECEL_DONE_MAG       0.001f

/* 配合 HYD_THRESH_STOP_DECEL_DONE_MAG 使用：实测 AXIS_REF.velocity 绝对值
 * 跌破该阈值视为"实际已停"。
 * 单位：mm/s（与 velocity 同维度）。
 * 原值：motion_control.c:1824 `0.01f`。 */
#define HYD_THRESH_STOP_VEL_DONE_MAG         0.01f

/* Stop-decel watchdog completion threshold for plannerOutput.targetVelocity.
 * 停车减速完成后，主循环再次判定 decelerate-only 段完成时使用的速度阈值。
 * 单位：mm/s（与 HYD_REAL targetVelocity 同维度）。
 * 原值：motion_control.c:1866 `0.001`，已 f-typed 与同组 _MAG 常量保持一致。 */
#define HYD_THRESH_DECEL_TARGET_VEL_DONE     0.001f

/* 停车 watchdog：ideal-stop time × N + slack(s) 后强制升级 FAULT.
 * 原值：motion_control.c:1839 `5.0f * idealStopTime + 1.0f`. */
#define HYD_THRESH_STOP_TIMEOUT_IDEAL_MULT   5.0f
#define HYD_THRESH_STOP_TIMEOUT_SLACK_S      1.0f

/* 液压轴在指令流量归零后通常仍需依靠摩擦和油液压缩性自然收敛。
 * 未显式配置 segment.timeoutLimit 时，为这段自然停机保留最小观察窗口。
 * 该值是安全兜底的默认值，设备可在标定后通过 segment.timeoutLimit 覆盖。 */
#define HYD_THRESH_STOP_TIMEOUT_NATURAL_MIN_S 30.0f

/* --- 短行程可达峰值下限（src/motion_planner.c D2 vp cap） --- */

/* 语义A 短行程可达峰值（freshVp）的结果型爬行闸门下限。
 * 单位：mm/s（与 velocity / plannerOutput.targetVelocity 同维度）。
 * 用途：可达峰值低于该值（或非有限）时不施加 vp cap，保持 maxV 目标的
 * 快速包络/落点下限削顶再逼近——低于该值的行程属亚死区噪声，恒时间
 * 迷你梯形会以亚 mm/s 爬行完成，造成泵死区滞止。
 * 出处：本计划 Task 2/5 裁定链（2026-11-10 decel-semantics-and-reachability）。 */
#ifndef HYD_THRESH_SHORT_STROKE_MIN_PEAK
    #define HYD_THRESH_SHORT_STROKE_MIN_PEAK 1.0f
#endif

/* --- 零终速液压纯滞后补偿（src/motion_planner.c 零终速 blend 刹车） --- */

/* 泵指令到执行器速度响应之间的纯滞后默认值（参数 HYDRAULIC_RESPONSE_DELAY）。
 * 0 表示不补偿（保持原有零终速刹车触发距离与零延迟包络）。
 * 单位：ms。 */
#ifndef HYD_DEFAULT_HYDRAULIC_RESPONSE_DELAY_MS
    #define HYD_DEFAULT_HYDRAULIC_RESPONSE_DELAY_MS 0.0f
#endif

/* 参数 HYDRAULIC_RESPONSE_DELAY 允许写入的上限。单位：ms。 */
#ifndef HYD_MAX_HYDRAULIC_RESPONSE_DELAY_MS
    #define HYD_MAX_HYDRAULIC_RESPONSE_DELAY_MS 200.0f
#endif

/* --- 泵流量百分比斜坡锚定（src/motion_control.c MoveContinuousAbsolute） --- */

/* 段启动锚定流量斜坡时，|q_target − q0| ≤ 该比例 × Q_base 视为“同流量续接”，
 * 斜坡速率取 Q_base / t_acc，而不是 |Δq| / t（Δq 很小时速率趋近 0，上限被
 * 规划器短暂下探带下来后爬不回去）。
 * 取值依据（终审 2026-11-19）：同百分比链式续接实测 Δq ≈ 0.003~0.66 L/min
 * （Q_base = 80.75 L/min，即 < 0.9%），0.02 留约 2 倍余量；真实换挡的 Δq 为
 * 数十 L/min（如合模 95%→45% 约 39.5 L/min，≈ 49%），仍走固定耗时语义。
 * 单位：无量纲（相对 Q_base）。 */
#ifndef HYD_FLOW_PERCENT_RAMP_EQUAL_RATIO
    #define HYD_FLOW_PERCENT_RAMP_EQUAL_RATIO 0.02f
#endif

/* --- 压力 ceiling 诊断 debounce / startup-suppress（motion_control.c Init） --- */

/* PRESSURE_CEILING_EXCEEDED 触发前的 debounce 时长。短于一般 pressure
 * deviation debounce，因为 ceiling 违规已超出安全包络，必须更快反应。
 * 单位：秒（与 HYD_TIME 字段同维度）。
 * 原值：motion_control.c:2093 `0.05`，已 f-typed 与同组 _MAG 常量保持一致。 */
#define HYD_THRESH_PRESSURE_CEILING_DEBOUNCE_S        0.05f

/* 段启动后多久内抑制 PRESSURE_CEILING_EXCEEDED 误报（pressure 在压力建立
 * 阶段会有大幅瞬态）。
 * 单位：秒（与 HYD_TIME 字段同维度）。
 * 原值：motion_control.c:2094 `0.10`，已 f-typed 与同组 _MAG 常量保持一致。 */
#define HYD_THRESH_PRESSURE_CEILING_STARTUP_SUPPRESS_S 0.10f

/* PRESSURE_CEILING_EXCEEDED 持续多少秒后升级为 PRESSURE_CEILING_VIOLATED（FAULT）.
 * 单位：秒（与 HYD_TIME 字段同维度）。
 * 原值：motion_control.c:2096 `0.30`，已 f-typed 与同组 _MAG 常量保持一致。 */
#define HYD_THRESH_PRESSURE_CEILING_FAULT_ESCALATION_S 0.30f

/* --- Pressure closed-loop forward flow cap --- */

/* Percentage of effective pump flow capacity, in (0, 100]. */
#ifdef HYD_PRESSURE_HANDLE_BASE_MAX_FLOW
#error "Migrate the old L/min limit to HYD_PRESSURE_MODE_MAX_FLOW_PERCENT"
#endif
#ifndef HYD_PRESSURE_MODE_MAX_FLOW_PERCENT
#define HYD_PRESSURE_MODE_MAX_FLOW_PERCENT 100.0f
#endif

/* 105 clamp, pressure cap raised within one target. Rates are in rpm/s. */
#ifndef HYD_CLAMP_RISE_RPM_S
#define HYD_CLAMP_RISE_RPM_S 56666.667f
#endif
#ifndef HYD_CLAMP_RECOVERY_RPM_S
#define HYD_CLAMP_RECOVERY_RPM_S HYD_CLAMP_RISE_RPM_S
#endif
#ifndef HYD_CLAMP_TRACK_SCANS
#define HYD_CLAMP_TRACK_SCANS 12U
#endif
#if HYD_CLAMP_TRACK_SCANS < 1 || HYD_CLAMP_TRACK_SCANS > 65535
#error "HYD_CLAMP_TRACK_SCANS must fit a nonzero 16-bit countdown"
#endif
#ifndef HYD_CLAMP_STABLE_SCANS
#define HYD_CLAMP_STABLE_SCANS 50U
#endif
#ifndef HYD_CLAMP_MAX_RECOVERIES
#define HYD_CLAMP_MAX_RECOVERIES 8U
#endif
#ifndef HYD_CLAMP_RECOVERY_SCANS
#define HYD_CLAMP_RECOVERY_SCANS 750U
#endif
#if HYD_CLAMP_STABLE_SCANS < 1 || HYD_CLAMP_STABLE_SCANS > 255 || \
    HYD_CLAMP_MAX_RECOVERIES < 1 || HYD_CLAMP_MAX_RECOVERIES > 255 || \
    HYD_CLAMP_RECOVERY_SCANS < 1 || HYD_CLAMP_RECOVERY_SCANS > 65535
#error "Clamp hold and recovery budgets must fit their nonzero counters"
#endif

/* 压力段名义保压前馈（src/motion_control.c；docs/data_deg/bug3/105_PI低压模保提速方案.md §4）。
 * 配置了 ksys（参数 34）时前馈取参考压力下的泄漏流量 r/(ksys·G)；未辨识 ksys 的轴
 * 沿用 2026-09 上机经验值：段流量（截到本段流量上限）的该比例。单位：无量纲。 */
#ifndef HYD_PRESSURE_LEGACY_FF_FLOW_RATIO
    #define HYD_PRESSURE_LEGACY_FF_FLOW_RATIO (1.0f / 3.5f)
#endif

/* --- 压力限制保护阈值（src/output_limiter.c） --- */

/* 速度段限压 PI（spec 2026-11-26 §4–§5）：Q = min(Q_v, Kp·(Plim − P) + I)，
 * 压力环未被选中时 I 跟踪上一拍实际执行流量。参数 40/41 为 0 时用下列默认值。
 * 按油阀全关 Kq = 3.2 bar/s/rpm、G = 20 rpm/(L/min)、fc = 10 Hz 设计：
 * Kp = 2π·fc/(Kq·G) ≈ 1.0，Ki = Kp·2π·fc/4 ≈ 16（Ti ≈ 64 ms）。
 * 同一泵上任何轴的 Kq 都不高于油阀全关值，所以默认值对所有轴稳定。 */
#define HYD_THRESH_PRESSURE_LIMIT_PI_KP          1.0f   /* L/min per bar */
#define HYD_THRESH_PRESSURE_LIMIT_PI_KI          16.0f  /* L/min per (bar·s) */

/* 速度段限压制动点交接（spec 2026-12-10 §4.2），参数 46 > 0 时启用。 */

/* 参考轨迹制动减速度。单位：bar/s²。 */
#ifndef HYD_THRESH_PRESSURE_LIMIT_BRAKE_DECEL
    #define HYD_THRESH_PRESSURE_LIMIT_BRAKE_DECEL 8000.0f
#endif

/* 参考轨迹在制动曲线允许范围内的最低爬升速率。单位：bar/s。 */
#ifndef HYD_THRESH_PRESSURE_LIMIT_REF_MIN_RATE
    #define HYD_THRESH_PRESSURE_LIMIT_REF_MIN_RATE 50.0f
#endif

/* 螺杆速度一阶低通系数。无量纲。 */
#ifndef HYD_THRESH_PRESSURE_LIMIT_VEL_ALPHA
    #define HYD_THRESH_PRESSURE_LIMIT_VEL_ALPHA 0.1f
#endif

/* 速度链路重新被选中且 P < Plim − 此值时回到待命。单位：bar。 */
#ifndef HYD_THRESH_PRESSURE_LIMIT_REARM_BAR
    #define HYD_THRESH_PRESSURE_LIMIT_REARM_BAR 5.0f
#endif

/* 段末判断需要的最低螺杆速度。单位：mm/s。 */
#ifndef HYD_THRESH_PRESSURE_LIMIT_GUARD_MIN_VEL
    #define HYD_THRESH_PRESSURE_LIMIT_GUARD_MIN_VEL 1.0f
#endif

/* 对外限压标志置位门槛：P ≥ Plim − 此值。单位：bar。 */
#ifndef HYD_THRESH_PRESSURE_LIMIT_REACHED_BAR
    #define HYD_THRESH_PRESSURE_LIMIT_REACHED_BAR 2.0f
#endif

/* Retained for source compatibility with older integrations. Process
 * pressure limiting no longer escalates these timers to a library fault. */
#define HYD_THRESH_PRESSURE_LIMIT_DEBOUNCE_S     0.20f
#define HYD_THRESH_PRESSURE_LIMIT_FAULT_ESCALATION_S  1.0f

/* --- 压力闭环二自由度结构（src/ramp_controller.c、src/pressure_controller.c、
 *     src/motion_control.c；spec 2026-11-23 §4.2–§4.4） --- */

/* η：参考轨迹速率上限只占可用流量的这一比例，余量留给反馈。
 * v_rise = η·Kq_f·max(Qmax − Pt/R_f, r·Qmax)，v_fall = η·Kq_f·max(|Qrev| + Pt/R_f, r·Qmax)。
 * 单位：无量纲。 */
#ifndef HYD_THRESH_PRESSURE_PROFILE_RATE_MARGIN
    #define HYD_THRESH_PRESSURE_PROFILE_RATE_MARGIN 0.6f
#endif

/* 上式中的 r：保压流量接近 Qmax 时，速率上限不低于 r·Qmax 对应的速率。
 * 单位：无量纲（相对 Qmax）。 */
#ifndef HYD_THRESH_PRESSURE_PROFILE_MIN_FLOW_RATIO
    #define HYD_THRESH_PRESSURE_PROFILE_MIN_FLOW_RATIO 0.1f
#endif

/* 参数 38 PRESSURE_BRAKE_TIME 为 0 时的制动时间：减速度 = 速率上限 / 该时间。
 * 单位：s。 */
#ifndef HYD_THRESH_PRESSURE_PROFILE_BRAKE_TIME_S
    #define HYD_THRESH_PRESSURE_PROFILE_BRAKE_TIME_S 0.12f
#endif

/* 参数 38 允许写入的上限。单位：ms。 */
#ifndef HYD_MAX_PRESSURE_BRAKE_TIME_MS
    #define HYD_MAX_PRESSURE_BRAKE_TIME_MS 2000.0f
#endif

/* 反馈误差用的参考延迟拍数（1 拍 = 1 ms），与“MA3 + 伺服起步”的回路延迟匹配，
 * 前馈正常起效时反馈不抢油。整数，数组维度。 */
#ifndef HYD_PRESSURE_REF_DELAY_SAMPLES
    #define HYD_PRESSURE_REF_DELAY_SAMPLES 12
#endif

/* --- 目标压力为 0 的最大速率卸压（src/pressure_controller.c、src/motion_control.c；
 *     docs/data_deg/inject-org-1126，2026-11-30） ---
 * 段目标 < HYD_THRESH_PRESSURE_ZERO_TARGET_BAR 时不走参考轨迹和 PI：以卸压反转流量
 * 全速卸压，压力降到 DUMP_END 后在 DUMP_FADE 内线性淡出到 0，之后保持 0，压力回升
 * 超过 DUMP_REARM 才再次卸压（不在低压区来回启停，避免继电器式振荡）。 */

/* 视为“目标压力为 0”的上限。单位：bar。 */
#ifndef HYD_THRESH_PRESSURE_ZERO_TARGET_BAR
    #define HYD_THRESH_PRESSURE_ZERO_TARGET_BAR 0.1f
#endif

/* 全速卸压结束压力。单位：bar。 */
#ifndef HYD_THRESH_PRESSURE_DUMP_END_BAR
    #define HYD_THRESH_PRESSURE_DUMP_END_BAR 1.0f
#endif

/* 卸压结束后反转流量的淡出时间，避免油泵急停在压力传感器上造成的冲击。单位：s。 */
#ifndef HYD_THRESH_PRESSURE_DUMP_FADE_S
    #define HYD_THRESH_PRESSURE_DUMP_FADE_S 0.04f
#endif

/* 卸压完成后压力回升超过此值才再次卸压。单位：bar。 */
#ifndef HYD_THRESH_PRESSURE_DUMP_REARM_BAR
    #define HYD_THRESH_PRESSURE_DUMP_REARM_BAR 5.0f
#endif

/* 参数 42 PRESSURE_RELIEF_SPEED 为 0 时的卸压反转转速 = 该比例 × 泵转速上限。
 * 单位：无量纲。 */
#ifndef HYD_PRESSURE_RELIEF_SPEED_RATIO
    #define HYD_PRESSURE_RELIEF_SPEED_RATIO 0.16f
#endif

/* --- PI 反馈陷波（src/notch_filter.c；spec 2026-12-05 §4.2） ---
 * N(s) = (s² + 2·ζn·ω·s + ω²)/(s² + 2·ζd·ω·s + ω²)，双线性变换并在中心频率预畸变。
 * ζn 决定中心深度（0.05 ≈ −23 dB），ζd 决定宽度。只进入模型路径 PI 的误差。 */
#ifndef HYD_PRESSURE_NOTCH_DEPTH_ZETA
    #define HYD_PRESSURE_NOTCH_DEPTH_ZETA 0.05f
#endif
#ifndef HYD_PRESSURE_NOTCH_WIDTH_ZETA
    #define HYD_PRESSURE_NOTCH_WIDTH_ZETA 0.7f
#endif

/* 参数 43 允许的中心频率（0 = 关闭）。单位：Hz。 */
#ifndef HYD_PRESSURE_NOTCH_MIN_HZ
    #define HYD_PRESSURE_NOTCH_MIN_HZ 20.0f
#endif
#ifndef HYD_PRESSURE_NOTCH_MAX_HZ
    #define HYD_PRESSURE_NOTCH_MAX_HZ 200.0f
#endif

/* --- 压力推进/交接（src/pressure_controller.c、src/motion_control.c；spec 2026-12-05 §4.1） ---
 * 参数 44 > 0 且段目标 ≥ 参数 44 时启用。推进期间输出本段流量上限，积分保持，参考贴住实测。
 * 当 T − P ≤ v·Td + v²/(2·BRAKE_DECEL) + MARGIN 时交接，Td = HYD_PRESSURE_REF_DELAY_SAMPLES × 1 ms。 */

/* 推进判据专用的压力变化率一阶滤波系数（τ ≈ 9.5 ms）。不借用参数 19：IEC 路径默认
 * 0.5，叠加实测噪声后最坏 t100 达 1009 ms。无量纲。 */
#ifndef HYD_THRESH_PRESSURE_PUSH_RATE_ALPHA
    #define HYD_THRESH_PRESSURE_PUSH_RATE_ALPHA 0.1f
#endif

/* 交接后参考轨迹的减速度下限。单位：bar/s²。 */
#ifndef HYD_THRESH_PRESSURE_PUSH_BRAKE_DECEL
    #define HYD_THRESH_PRESSURE_PUSH_BRAKE_DECEL 15000.0f
#endif

/* 交接余量。单位：bar。 */
#ifndef HYD_THRESH_PRESSURE_PUSH_MARGIN_BAR
    #define HYD_THRESH_PRESSURE_PUSH_MARGIN_BAR 3.0f
#endif

/* 再次进入推进：参考 − 实测 超过该值。单位：bar。 */
#ifndef HYD_THRESH_PRESSURE_PUSH_LAG_BAR
    #define HYD_THRESH_PRESSURE_PUSH_LAG_BAR 5.0f
#endif

/* 再次进入推进所需的连续拍数（1–255）。 */
#ifndef HYD_THRESH_PRESSURE_PUSH_DWELL_SCANS
    #define HYD_THRESH_PRESSURE_PUSH_DWELL_SCANS 15
#endif

/* 再次进入推进时，压力变化率须低于该值，表示压力被机构吃住。单位：bar/s。 */
#ifndef HYD_THRESH_PRESSURE_PUSH_STALL_RATE
    #define HYD_THRESH_PRESSURE_PUSH_STALL_RATE 200.0f
#endif

/* --- 压力段运动流量前馈（src/pressure_controller.c、src/motion_control.c；
 *     docs/data_deg/bug3/105_PI低压模保提速方案.md §3） ---
 * 参数 45 > 0、参数 44 > 0 且段目标 < 参数 44 时启用（模型路径、非推进、非卸压）。
 * 预测压力 P + max(dP/dt, 0)·Td ≤ T − MARGIN 且轴沿驱动方向的位置变化率 ≥ 参数 45 时，
 * 前馈份额 s 在 RAMP 时间内升到 1，泵流量补到本段流量上限；预测压力越线的当拍 s = 0。
 * dP/dt 与推进判据共用，Td = HYD_PRESSURE_REF_DELAY_SAMPLES × 1 ms。 */

/* 切断余量：预测压力高于 T − MARGIN 即撤出前馈。单位：bar。 */
#ifndef HYD_THRESH_PRESSURE_MOTION_MARGIN_BAR
    #define HYD_THRESH_PRESSURE_MOTION_MARGIN_BAR 1.5f
#endif

/* 份额 s 从 0 到 1 的渐入时间，也是停止运动后的慢退时间。单位：s。 */
#ifndef HYD_THRESH_PRESSURE_MOTION_RAMP_S
    #define HYD_THRESH_PRESSURE_MOTION_RAMP_S 0.05f
#endif

/* 运动判据用的位置变化率一阶滤波时间常数。单位：s。 */
#ifndef HYD_THRESH_PRESSURE_MOTION_RATE_TAU_S
    #define HYD_THRESH_PRESSURE_MOTION_RATE_TAU_S 0.01f
#endif

/* --- 泵轴角同步纹波补偿（src/pressure_ripple_comp.c；spec 2026-11-23 §4.5） --- */

/* LMS 学习速率。单位：1/s。 */
#ifndef HYD_THRESH_PRESSURE_RIPPLE_MU
    #define HYD_THRESH_PRESSURE_RIPPLE_MU 4.0f
#endif

/* 次级通道模型里的纯延迟。单位：s。 */
#ifndef HYD_THRESH_PRESSURE_RIPPLE_PATH_DELAY_S
    #define HYD_THRESH_PRESSURE_RIPPLE_PATH_DELAY_S 0.006f
#endif

/* 低于该泵转速不学习。单位：rpm。 */
#ifndef HYD_THRESH_PRESSURE_RIPPLE_MIN_RPM
    #define HYD_THRESH_PRESSURE_RIPPLE_MIN_RPM 3.0f
#endif

/* |误差| 不小于该值时不学习。单位：bar。 */
#ifndef HYD_THRESH_PRESSURE_RIPPLE_MAX_ERROR
    #define HYD_THRESH_PRESSURE_RIPPLE_MAX_ERROR 3.0f
#endif

/* 参考静止并且反馈有效持续该时间后，才开始学习和淡入。单位：s。 */
#ifndef HYD_THRESH_PRESSURE_RIPPLE_HOLD_S
    #define HYD_THRESH_PRESSURE_RIPPLE_HOLD_S 0.05f
#endif

/* 输出淡入 / 淡出时间。单位：s。 */
#ifndef HYD_THRESH_PRESSURE_RIPPLE_FADE_IN_S
    #define HYD_THRESH_PRESSURE_RIPPLE_FADE_IN_S 0.05f
#endif
#ifndef HYD_THRESH_PRESSURE_RIPPLE_FADE_OUT_S
    #define HYD_THRESH_PRESSURE_RIPPLE_FADE_OUT_S 0.02f
#endif

/* 每阶补偿流量幅值上限。单位：L/min。 */
#ifndef HYD_THRESH_PRESSURE_RIPPLE_MAX_FLOW
    #define HYD_THRESH_PRESSURE_RIPPLE_MAX_FLOW 1.5f
#endif

/* 2N 阶频率不低于该值时淡出且不学习（采样 1 kHz，相位模型失真）。单位：Hz。 */
#ifndef HYD_THRESH_PRESSURE_RIPPLE_MAX_FREQ_HZ
    #define HYD_THRESH_PRESSURE_RIPPLE_MAX_FREQ_HZ 100.0f
#endif

/* 参数 39 PUMP_RIPPLE_ORDER 允许写入的上限（整数）。 */
#ifndef HYD_MAX_PUMP_RIPPLE_ORDER
    #define HYD_MAX_PUMP_RIPPLE_ORDER 64
#endif

/* --- 软限位保护阈值（src/output_limiter.c） --- */

/* 软限位默认减速带宽度（当 cylinderConfig.softLimitBandMm 未设置时的参考值）。
 * 实际使用 cylinderConfig.softLimitBandMm 字段，此处仅作文档参考。
 * 单位：mm。 */
#define HYD_THRESH_SOFT_LIMIT_DEFAULT_BAND_MM    5.0f

/* 软限位 FAULT 触发前的 debounce 时长（position 到达极限后）。
 * 单位：秒。 */
#define HYD_THRESH_SOFT_LIMIT_FAULT_DEBOUNCE_S   0.50f


#define HYD_MAX_AXIS_MOTION  16 /* 最大液压轴数量，包括合模、射胶、顶出、座台、中子等；20 → 16 腾出 .motionAlgoSection 空间（spec 2026-12-10 U3） */

/* STM32 目标上 .motionAlgoSection 的容量（motion_interface.c 把
 * HYD_MotionControlFB_inst[HYD_MAX_AXIS_MOTION] 放在该段）。63 KB = 64,512 B。
 * 主机端由 tests/test_fb_pool_budget.c 以 -fshort-enums 守护（spec 2026-12-05 §5）。 */
#ifndef HYD_MOTION_ALGO_SECTION_BYTES
#define HYD_MOTION_ALGO_SECTION_BYTES (63U * 1024U)
#endif

#ifndef HYD_MAX_TOGGLE_MECHANISMS
#define HYD_MAX_TOGGLE_MECHANISMS HYD_MAX_AXIS_MOTION
#endif

#ifndef HYD_MAX_TOGGLE_VALIDATIONS
#define HYD_MAX_TOGGLE_VALIDATIONS 1
#endif

#ifndef HYD_ENABLE_MECHANISM_TELEMETRY
#define HYD_ENABLE_MECHANISM_TELEMETRY 1
#endif

/* ============================================================================
 * 14C. 泵反向转速边界
 *
 * 压力闭环的反向卸压使用与正向相同的 pumpSpeedLimit，实际策略下限由
 * 压力控制器外层通过 outputMin 统一下发。该宏保留为硬件兼容点，默认
 * 为 1.0，避免在流量转速换算和最终限幅器中再次引入额外的反向缩放。
 * ============================================================================ */
#define HYD_PUMP_NEGATIVE_SPEED_RATIO      1.0f

/* Default pump speed slew rates for sign-reversal protection (rpm/s). Normal
 * motion and pressure handovers use the planner/limiter result directly.
 * Protected STOP and FAULT paths retain immediate zero output. */
#ifndef HYD_PUMP_DEFAULT_ACCELERATION_RPM_PER_SECOND
#define HYD_PUMP_DEFAULT_ACCELERATION_RPM_PER_SECOND 20000.0f
#endif
#ifndef HYD_PUMP_DEFAULT_DECELERATION_RPM_PER_SECOND
#define HYD_PUMP_DEFAULT_DECELERATION_RPM_PER_SECOND 40000.0f
#endif

/* ============================================================================
 * 15. 配置导出接口
 * ============================================================================ */

/* 获取配置信息的接口（用于运行时查询） */
typedef struct {
    int maxSegments;
    int maxSegmentTagValue;
    int maxNameLength;       /* Legacy: kept for backward compatibility, same as maxSegmentTagValue */
    int maxHistoryDepth;       /* Always 1 — history now retains only the latest snapshot */
    int diagnosticHistoryEnabled;
    int pressureLoopTelemetryEnabled;
    int executionReferenceEnabled;
    const char* versionString;
    const char* buildTime;
} HYD_ConfigInfo;

/* 获取配置信息（实现位于motion_utils.c） */
HYD_ConfigInfo HYD_GetConfigInfo(void);

#endif /* HYD_CONFIG_H */
