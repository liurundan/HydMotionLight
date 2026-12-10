#ifndef HYD_OUTPUT_LIMITER_H
#define HYD_OUTPUT_LIMITER_H

#include "common_types.h"

typedef struct {
    /* --- 原有字段 --- */
    HYD_REAL requestedFlow;
    HYD_REAL requestedPumpSpeed;
    HYD_REAL flowToPumpSpeedGain;
    HYD_REAL pumpSpeedLimit;
    HYD_ProtectionAction protectionAction;
    HYD_REAL derateRatio;

    /* Resolved strategy lower bound [L/min].  The effective lower bound is
     * max(minimumFlow, hardware reverse-flow capability). */
    HYD_REAL minimumFlow;

    /* Legacy compatibility flag.  New callers must provide minimumFlow; this
     * flag is used only when minimumFlow is zero and no canonical negative
     * policy was supplied by an older caller. */
    HYD_BOOL allowNegativeFlow;

    /* --- 压力限制（新增） --- */
    HYD_REAL actualPressure;         /* 当前压力反馈 [bar] */
    HYD_REAL effectiveMaxPressure;   /* 生效的最大压力限制 [bar], 0 = 不启用 */
    HYD_REAL pressureLimitKp;        /* 限压 PI 比例增益 [L/min/bar]，<= 0 用默认值 */
    HYD_REAL pressureLimitKi;        /* 限压 PI 积分增益 [L/min/(bar·s)]，<= 0 用默认值 */
    HYD_REAL previousCommandFlow;    /* 上一拍实际执行流量 [L/min]，PI 未选中时的积分跟踪源 */
    HYD_REAL deltaTime;              /* 本拍周期 [s]，非正或非有限时按 1 ms */

    /* --- 软限位（新增） --- */
    HYD_REAL actualPosition;         /* 当前位置反馈 [mm]（电子尺） */
    HYD_REAL strokeMm;               /* 正向极限 [mm], 0 = 不启用 */
    HYD_REAL softLimitRetractMm;     /* 负向极限 [mm] */
    HYD_REAL softLimitBandMm;        /* 减速带宽度 [mm], 0 = 不启用 */
    HYD_MotionDirection direction;   /* 当前运动方向 */

    /* --- 时间（新增，用于 debounce/升级计时） --- */
    HYD_TIME currentTime;            /* 当前时间戳 [s] */

    /* --- 限压制动点交接（spec 2026-12-10 §4.1–§4.5），条件见 HYD_OutputLimiter_IsBrakeEnabled --- */
    HYD_REAL pressureLimitBrakeMarginBar; /* 制动余量 M [bar]（参数 46），0 = 关 */
    HYD_REAL pressureLimitKq;        /* 限压前馈有效 Kq [bar/s/rpm]：参数 47，为 0 时取参数 37 */
    HYD_REAL ksysBarPerRpm;          /* 系统增益 ksys [bar/rpm]（参数 34） */
    HYD_REAL velocityToFlowGain;     /* 段 Kv [L/min per mm/s] */
    HYD_REAL drivenVelocity;         /* 沿驱动方向投影的实测速度 [mm/s] */
    HYD_BOOL hasTargetPosition;      /* 段有位置目标：段末判断（§4.5）生效 */
    HYD_REAL remainingStroke;        /* 沿驱动方向剩余行程 [mm] */
} HYD_OutputLimiterInput;

typedef struct {
    HYD_REAL commandFlow;
    HYD_REAL pumpSpeed;
    HYD_BOOL derated;

    /* --- 保护状态输出（新增） --- */
    HYD_BOOL pressureLimitActive;    /* 限压 PI 本拍被选中（Q_p < Q_v） */
    HYD_BOOL pressureLimitReached;   /* 对外限压标志（spec 2026-12-10 §4.4 第 7 条）：本拍被选中且
                                      * 交接后 P 曾到 Plim − REACHED_BAR；非制动模式下恒等于 pressureLimitActive */
    HYD_BOOL softLimitActive;        /* 软限位减速正在生效 */
    HYD_DiagnosticCode diagnosticCode; /* 最高优先级的保护诊断码, NONE = 无 */
} HYD_OutputLimiterOutput;

/* output_limiter 内部持久状态（由调用方持有，每段开始时 reset） */
typedef struct {
    /* 限压 PI：上一拍是否被选中、积分 [L/min]。位置/速度段不升级为库级故障。 */
    HYD_BOOL pressureLimitActive;
    HYD_REAL pressureLimitIntegral;

    /* 软限位计时 */
    HYD_BOOL softLimitBreachActive;    /* 当前是否处于越界状态 */
    HYD_TIME softLimitBreachStartTime; /* 越界开始时间 */
    HYD_BOOL softLimitFaultEscalated;  /* 已升级为 FAULT */

    /* 限压制动点交接（spec 2026-12-10 §4.3–§4.4）。交接后的积分沿用 pressureLimitIntegral。 */
    HYD_BOOL brakePrimed;              /* 测量滤波已预置（段开始后第一拍置位） */
    HYD_BOOL brakeEngaged;             /* false = 待命，true = 交接后 */
    HYD_BOOL brakeReachedLatch;        /* 本次交接后 P 曾到 Plim − REACHED_BAR */
    HYD_UINT8 brakeDelayIndex;         /* 延迟线最旧一格的下标 */
    HYD_REAL brakePrevPressure;        /* 上一拍压力 [bar] */
    HYD_REAL brakeRate;                /* 滤波后的 Ṗ [bar/s] */
    HYD_REAL brakeVelocity;            /* 滤波后的驱动方向速度 [mm/s] */
    HYD_REAL brakeReference;           /* 参考 r [bar] */
    HYD_REAL brakeReferenceRate;       /* 参考斜率 ṙ [bar/s] */
    HYD_REAL brakeLimit;               /* 交接时的 Plim [bar]，改变即回到待命 */
    HYD_REAL brakeDelay[HYD_PRESSURE_REF_DELAY_SAMPLES]; /* 参考延迟线（Td） */
} HYD_OutputLimiterState;

/* 原有接口保留（向后兼容，不含保护逻辑） */
void HYD_OutputLimiter_Execute(const HYD_OutputLimiterInput* input,
                               HYD_OutputLimiterOutput* output);

/* 带状态的扩展版本（限压 PI 取小 + 软限位诊断） */
void HYD_OutputLimiter_ExecuteWithProtection(
    const HYD_OutputLimiterInput* input,
    HYD_OutputLimiterState* state,
    HYD_OutputLimiterOutput* output);

/* 重置保护状态（每段开始时调用） */
void HYD_OutputLimiter_ResetState(HYD_OutputLimiterState* state);

/* 限压制动模式是否启用（spec 2026-12-10 §4.1）：制动余量、effectiveMaxPressure、pressureLimitKq、
 * ksysBarPerRpm、flowToPumpSpeedGain、velocityToFlowGain 全部为有限正数时返回 true。 */
HYD_BOOL HYD_OutputLimiter_IsBrakeEnabled(const HYD_OutputLimiterInput* input);

#endif /* HYD_OUTPUT_LIMITER_H */
