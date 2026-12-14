#include "pressure_controller.h"
#include "debug_values.h"
#include <math.h>
#include <string.h>

#define HYD_LEGACY_PRESSURE_FLOW_KP 1.5
#define HYD_DEFAULT_PRESSURE_DERIVATIVE_FILTER_ALPHA 0.05

/* The pressure input has already been filtered by the sensor/data layer.
 * These thresholds are deliberately small and asymmetric: reverse flow is
 * admitted only while pressure is materially above the requested target. */
#define HYD_RELIEF_MIN_FEEDBACK_PRESSURE 5.0
#define HYD_RELIEF_STOP_TARGET_PRESSURE 0.1
#define HYD_RELIEF_ENTER_ERROR 2.0
#define HYD_RELIEF_EXIT_ERROR 0.5
#define HYD_RELIEF_TARGET_DROP 2.0

/* 配置指纹比较容差 */
#define HYD_RBF_CFG_EPS 1.0e-6f

typedef struct {
    HYD_PressureControllerType strategy;
    HYD_BOOL supportsIntegral;
    HYD_BOOL supportsDerivative;
    HYD_BOOL adaptive;
} HYD_PressureStrategySpec;

typedef struct {
    HYD_REAL minKp; HYD_REAL maxKp;
    HYD_REAL minKi; HYD_REAL maxKi;
    HYD_REAL minKd; HYD_REAL maxKd;
    HYD_REAL etaW; HYD_REAL etaC; HYD_REAL etaB;
    HYD_REAL etaP; HYD_REAL etaI; HYD_REAL etaD;
    /* 语义更新：>0 表示禁用压力速度阻尼（原为加速度前馈开关） */
    HYD_REAL disablePressureAccelFeedforward;
} HYD_RbfPidResolvedConfig;

typedef struct {
    const HYD_PressureStrategySpec* strategySpec;
    HYD_PressureControllerType strategy;
    HYD_REAL kp;
    HYD_REAL kpHigh;
    HYD_REAL gainBand;
    HYD_REAL ki;
    HYD_REAL kd;
    HYD_REAL integralLimit;
    HYD_REAL deadband;
    HYD_REAL filterAlpha;
    HYD_REAL derivativeFilterAlpha;
    HYD_REAL outputMin;
    HYD_REAL outputMax;
    HYD_REAL dt;
    HYD_REAL samplingPeriod;
    HYD_RbfPidResolvedConfig rbf;
} HYD_PressureResolvedConfig;

static const HYD_PressureStrategySpec HYD_PRESSURE_STRATEGY_SPECS[] = {
    {HYD_PRESSURE_CONTROLLER_P,       false, false, false},
    {HYD_PRESSURE_CONTROLLER_PI,      true,  false, false},
    {HYD_PRESSURE_CONTROLLER_PID,     true,  true,  false},
    {HYD_PRESSURE_CONTROLLER_RBF_PID, true,  true,  true},
    {HYD_PRESSURE_CONTROLLER_RBF_PI,  true,  false, true}
};

static const HYD_PressureStrategySpec* HYD_FindPressureStrategySpec(HYD_PressureControllerType strategy)
{
    size_t index;
    for (index = 0U;
         index < sizeof(HYD_PRESSURE_STRATEGY_SPECS) / sizeof(HYD_PRESSURE_STRATEGY_SPECS[0]);
         ++index) {
        if (HYD_PRESSURE_STRATEGY_SPECS[index].strategy == strategy) {
            return &HYD_PRESSURE_STRATEGY_SPECS[index];
        }
    }
    return NULL;
}

static const HYD_PressureStrategySpec* HYD_ResolvePressureStrategySpec(const HYD_MotionSegment* segment)
{
    const HYD_PressureStrategySpec* spec;
    if (segment != NULL) {
        spec = HYD_FindPressureStrategySpec(segment->pressureController);
        if (spec != NULL) return spec;
    }
    return HYD_FindPressureStrategySpec(HYD_PRESSURE_CONTROLLER_P);
}

static HYD_REAL HYD_ResolvePositiveOrDefault(HYD_REAL configuredValue, HYD_REAL defaultValue)
{
    return (configuredValue > 0.0) ? configuredValue : defaultValue;
}

static HYD_REAL HYD_ResolveGain(HYD_REAL configuredGain, HYD_REAL fallbackGain)
{
    return HYD_ResolvePositiveOrDefault(configuredGain, fallbackGain);
}

static HYD_REAL HYD_ResolveIntegralLimit(const HYD_MotionSegment* segment, const HYD_PressureControllerInput* input)
{
    HYD_REAL limit;

    if (segment == NULL) return 0.0;

    if (segment->pressureIntegralLimit > 0.0) {
        limit = segment->pressureIntegralLimit;
    } else if (segment->maxFlow > 0.0) {
        limit = segment->maxFlow;
    } else {
        limit = 0.0;
    }

    if (input != NULL && input->outputMax > 0.0 &&
        (limit <= 0.0 || input->outputMax < limit)) {
        limit = input->outputMax;
    }

    return limit;
}

static HYD_REAL HYD_ResolveFilterAlpha(const HYD_MotionSegment* segment)
{
    (void)segment;
    return 1.0;
}

static HYD_REAL HYD_ResolveDerivativeFilterAlpha(const HYD_MotionSegment* segment)
{
    if (segment == NULL) return HYD_DEFAULT_PRESSURE_DERIVATIVE_FILTER_ALPHA;
    if (segment->pressureDerivativeFilterAlpha > 0.0) {
        return HYD_ClampReal(segment->pressureDerivativeFilterAlpha, 0.0, 1.0);
    }
    return HYD_DEFAULT_PRESSURE_DERIVATIVE_FILTER_ALPHA;
}

static HYD_REAL HYD_ResolveDeadband(const HYD_MotionSegment* segment)
{
    if (segment == NULL || segment->pressureDeadband <= 0.0) return 0.0;
    return segment->pressureDeadband;
}

static HYD_REAL HYD_ApplyPressureDeadband(HYD_REAL error, HYD_REAL deadband)
{
    if (deadband <= 0.0 || fabs(error) <= deadband) {
        return deadband > 0.0 ? 0.0 : error;
    }
    return error > 0.0 ? error - deadband : error + deadband;
}

static HYD_REAL HYD_ResolveTrackedIntegralOutput(const HYD_MotionSegment* segment,
                                                 const HYD_PressureControllerInput* input,
                                                 HYD_REAL feedforwardFlow,
                                                 HYD_REAL proportionalTerm,
                                                 HYD_REAL derivativeTerm,
                                                 HYD_REAL trackedOutputFlow,
                                                 HYD_BOOL isInitTracking)
{
    HYD_REAL trackedIntegral;
    HYD_REAL integralLimit;

    if (input == NULL) return 0.0;

    trackedIntegral = trackedOutputFlow - feedforwardFlow
                    - proportionalTerm - derivativeTerm;
    integralLimit = HYD_ResolveIntegralLimit(segment, input);

    /* 初始跟踪拍不施加积分限幅，让积分完整携带前段历史流量，实现无扰切换。
     * 后续正常拍仍然限幅，防止积分饱和。 */
    if (!isInitTracking && integralLimit > 0.0) {
        trackedIntegral = HYD_ClampReal(trackedIntegral, -integralLimit, integralLimit);
    }

    return trackedIntegral;
}

static HYD_REAL HYD_ResolveAdaptiveSamplingPeriod(const HYD_PressureControllerState* state, HYD_REAL dt)
{
    (void)state;
    (void)dt;
    return HYD_DEFAULT_RBF_PID_SAMPLING_PERIOD;
}

static HYD_REAL HYD_ResolvePumpCapabilityMin(const HYD_PressureControllerInput* input)
{
    if (input == NULL || !isfinite(input->flowToPumpSpeedGain) ||
        !isfinite(input->pumpSpeedLimit) || input->flowToPumpSpeedGain <= 0.0 ||
        input->pumpSpeedLimit < 0.0) {
        /* Unit-level callers may omit pump metadata.  Preserve the requested
         * policy lower bound; the pump converter remains the final hardware
         * safety boundary when its configuration is available. */
        return (input != NULL && isfinite(input->outputMin) && input->outputMin < 0.0)
            ? input->outputMin : 0.0;
    }

    return -input->pumpSpeedLimit * HYD_PUMP_NEGATIVE_SPEED_RATIO /
           input->flowToPumpSpeedGain;
}

static HYD_BOOL HYD_ShouldClampReverseFlow(const HYD_PressureControllerInput* input)
{
    return input != NULL && isfinite(input->targetPressure) &&
           isfinite(input->measuredPressure) &&
           input->targetPressure < HYD_RELIEF_STOP_TARGET_PRESSURE &&
           input->measuredPressure < HYD_RELIEF_MIN_FEEDBACK_PRESSURE;
}

static void HYD_UpdateReliefState(HYD_PressureControllerState* state,
                                  const HYD_PressureControllerInput* input)
{
    HYD_REAL pressureError;
    HYD_REAL targetDrop;
    HYD_REAL targetRate;

    if (state == NULL || input == NULL || !isfinite(input->targetPressure) ||
        !isfinite(input->measuredPressure)) {
        return;
    }

    pressureError = input->targetPressure - input->measuredPressure;
    targetDrop = state->targetPressureInitialized ?
                 state->previousTargetPressure - input->targetPressure : 0.0;
    /* A profiled reference never drops 2 bar in one scan; a falling slope
     * is what admits reverse relief there. Legacy ramp reports 0. */
    targetRate = isfinite(input->targetPressureRate) ? input->targetPressureRate : 0.0;

    if (!state->reliefActive) {
        if (input->measuredPressure > HYD_RELIEF_MIN_FEEDBACK_PRESSURE &&
            (pressureError <= -HYD_RELIEF_ENTER_ERROR ||
             targetDrop >= HYD_RELIEF_TARGET_DROP ||
             targetRate < 0.0)) {
            state->reliefActive = HYD_TRUE;
        }
    } else if ((input->measuredPressure <= HYD_RELIEF_MIN_FEEDBACK_PRESSURE ||
                pressureError >= -HYD_RELIEF_EXIT_ERROR) &&
               targetRate >= 0.0) {
        state->reliefActive = HYD_FALSE;
    }

    state->previousTargetPressure = input->targetPressure;
    state->targetPressureInitialized = HYD_TRUE;
}

static void HYD_ResolveRbfPidConfig(const HYD_MotionSegment* segment, HYD_RbfPidResolvedConfig* config)
{
    if (config == NULL) return;

    memset(config, 0, sizeof(*config));
    config->minKp = (HYD_REAL)PID_MIN_KP;
    config->maxKp = (HYD_REAL)PID_MAX_KP;
    config->minKi = (HYD_REAL)PID_MIN_KI;
    config->maxKi = (HYD_REAL)PID_MAX_KI;
    config->minKd = (HYD_REAL)PID_MIN_KD;
    config->maxKd = (HYD_REAL)PID_MAX_KD;
    config->etaW = (HYD_REAL)HYD_DEFAULT_RBF_W_LEARNING_RATE;
    config->etaC = (HYD_REAL)HYD_DEFAULT_RBF_C_LEARNING_RATE;
    config->etaB = (HYD_REAL)HYD_DEFAULT_RBF_B_LEARNING_RATE;
    config->etaP = (HYD_REAL)HYD_DEFAULT_PID_P_LEARNING_RATE;
    config->etaI = (HYD_REAL)HYD_DEFAULT_PID_I_LEARNING_RATE;
    config->etaD = (HYD_REAL)HYD_DEFAULT_PID_D_LEARNING_RATE;
    config->disablePressureAccelFeedforward = 0.0;

    if (segment == NULL) return;

    config->minKp = HYD_ResolvePositiveOrDefault(segment->pressureRbfConfig.minKp, config->minKp);
    config->maxKp = HYD_ResolvePositiveOrDefault(segment->pressureRbfConfig.maxKp, config->maxKp);
    config->minKi = HYD_ResolvePositiveOrDefault(segment->pressureRbfConfig.minKi, config->minKi);
    config->maxKi = HYD_ResolvePositiveOrDefault(segment->pressureRbfConfig.maxKi, config->maxKi);
    config->minKd = HYD_ResolvePositiveOrDefault(segment->pressureRbfConfig.minKd, config->minKd);
    config->maxKd = HYD_ResolvePositiveOrDefault(segment->pressureRbfConfig.maxKd, config->maxKd);
    config->etaW = HYD_ResolvePositiveOrDefault(segment->pressureRbfConfig.etaW, config->etaW);
    config->etaC = HYD_ResolvePositiveOrDefault(segment->pressureRbfConfig.etaC, config->etaC);
    config->etaB = HYD_ResolvePositiveOrDefault(segment->pressureRbfConfig.etaB, config->etaB);
    config->etaP = HYD_ResolvePositiveOrDefault(segment->pressureRbfConfig.etaP, config->etaP);
    config->etaI = HYD_ResolvePositiveOrDefault(segment->pressureRbfConfig.etaI, config->etaI);
    config->etaD = HYD_ResolvePositiveOrDefault(segment->pressureRbfConfig.etaD, config->etaD);
    config->disablePressureAccelFeedforward =
        segment->pressureRbfConfig.disablePressureAccelFeedforward > 0.0 ? 1.0 : 0.0;
}

static HYD_BOOL HYD_IsCenteredDebugGainWindow(HYD_REAL center,
                                             HYD_REAL minValue,
                                             HYD_REAL maxValue)
{
    HYD_REAL expectedMin;
    HYD_REAL expectedMax;
    HYD_REAL tolerance;

    if (!isfinite(center) || center <= 0.0 ||
        !isfinite(minValue) || !isfinite(maxValue)) {
        return HYD_FALSE;
    }

    expectedMin = center *
        ((HYD_REAL)1.0 - (HYD_REAL)HYD_RBF_DEBUG_GAIN_WINDOW_RATIO);
    expectedMax = center *
        ((HYD_REAL)1.0 + (HYD_REAL)HYD_RBF_DEBUG_GAIN_WINDOW_RATIO);
    tolerance = ((HYD_REAL)1.0 + fabs(center)) * (HYD_REAL)HYD_RBF_CFG_EPS;

    return fabs(minValue - expectedMin) <= tolerance &&
           fabs(maxValue - expectedMax) <= tolerance;
}

/* 压力归一化标量解析（供 Apply 与配置指纹比较共用，避免逻辑漂移） */
static HYD_REAL HYD_ResolvePressureNormalizationScale(const HYD_MotionSegment* segment)
{
    if (segment != NULL && segment->pressureCeiling > 0.0) {
        return segment->pressureCeiling;
    }
    if (segment != NULL && segment->targetPressure > 0.0) {
        HYD_REAL candidate = segment->targetPressure * 3.0;
        return (candidate > (HYD_REAL)MAX_PRESSURE) ? candidate : (HYD_REAL)MAX_PRESSURE;
    }
    return (HYD_REAL)MAX_PRESSURE;
}

static void HYD_ResolvePressureControllerConfig(const HYD_MotionSegment* segment,
                                                const HYD_PressureControllerState* state,
                                                const HYD_PressureControllerInput* input,
                                                HYD_PressureResolvedConfig* config)
{
    const HYD_PressureStrategySpec* strategySpec;

    if (config == NULL) return;

    memset(config, 0, sizeof(*config));
    strategySpec = HYD_ResolvePressureStrategySpec(segment);
    config->strategySpec = strategySpec;
    config->strategy = strategySpec->strategy;
    config->kp = HYD_ResolveGain((segment != NULL) ? segment->pressureKp : 0.0,
                                 HYD_LEGACY_PRESSURE_FLOW_KP);
    config->kpHigh = (segment != NULL && segment->pressureKpHigh > 0.0) ? segment->pressureKpHigh : 0.0;
    config->gainBand = (segment != NULL && segment->pressureGainBand > 0.0) ? segment->pressureGainBand : 0.2;
    config->ki = strategySpec->supportsIntegral ?
                 HYD_ResolveGain((segment != NULL) ? segment->pressureKi : 0.0, 0.0) : 0.0;
    config->kd = strategySpec->supportsDerivative ?
                 HYD_ResolveGain((segment != NULL) ? segment->pressureKd : 0.0, 0.0) : 0.0;
    config->integralLimit = HYD_ResolveIntegralLimit(segment, input);
    config->deadband = HYD_ResolveDeadband(segment);
    config->filterAlpha = HYD_ResolveFilterAlpha(segment);
    config->derivativeFilterAlpha = HYD_ResolveDerivativeFilterAlpha(segment);
    /* Lower bound is resolved once here and shared by both PID paths. */
    if (input != NULL) {
        HYD_REAL requestedMin = isfinite(input->outputMin) ? input->outputMin : 0.0;
        HYD_REAL reliefPolicyMin = (state != NULL && state->reliefActive &&
                                    !HYD_ShouldClampReverseFlow(input)) ? requestedMin : 0.0;
        HYD_REAL pumpCapabilityMin = HYD_ResolvePumpCapabilityMin(input);

        config->outputMin = reliefPolicyMin > pumpCapabilityMin ?
                            reliefPolicyMin : pumpCapabilityMin;
    } else {
        config->outputMin = 0.0;
    }

    config->outputMax = (input != NULL) ? input->outputMax : 0.0;
    if (config->outputMax < config->outputMin) config->outputMax = config->outputMin;

    config->dt = HYD_DEFAULT_RBF_PID_SAMPLING_PERIOD;
    config->samplingPeriod = HYD_ResolveAdaptiveSamplingPeriod(state, config->dt);

    HYD_ResolveRbfPidConfig(segment, &config->rbf);
}

/* ---- 正式版本：HYD_EnsureRbfPidInitialized ---- */
static void HYD_EnsureRbfPidInitialized(HYD_PressureControllerState* state,
                                        HYD_REAL samplingPeriod,
                                        HYD_REAL outputMax,
                                        HYD_REAL flowToPumpSpeedGain,
                                        HYD_REAL pumpSpeedLimit)
{
    HYD_REAL resolvedOutputMax;
    float fMaxFlow, fFlowRateLimit;

    if (state == NULL) return;

    resolvedOutputMax = (outputMax > 0.0) ? outputMax : 0.0;

    if (flowToPumpSpeedGain > 0.0 && pumpSpeedLimit >= 0.0) {
        fMaxFlow = (float)(pumpSpeedLimit / flowToPumpSpeedGain);
    } else {
        fMaxFlow = 0.0f;
    }

    if (fMaxFlow <= 0.0f) fMaxFlow = 90.0f;

    fFlowRateLimit = (resolvedOutputMax > 0.0 && fMaxFlow > 0.0f) ?
                     (float)(resolvedOutputMax / (HYD_REAL)fMaxFlow) : 1.0f;
    if (fFlowRateLimit > 1.0f) fFlowRateLimit = 1.0f;

    if (!state->rbfInitialized) {
        RBF_PID_Init(&state->rbfPid, (float)samplingPeriod, fMaxFlow, fFlowRateLimit);
        state->rbfInitialized = true;
    }

    state->rbfPid.sampling_period = (float)samplingPeriod;
    state->rbfPid.fMaxFlow = fMaxFlow;
    state->rbfPid.fFlowRateLimit = fFlowRateLimit;
    state->rbfPid.output_max_flow = (float)resolvedOutputMax;
}

/*
 * 配置指纹比较（P1-7）：全部 setter 配置与句柄当前值逐项比较，
 * 全部一致返回 HYD_TRUE，外层可跳过整块 setter 调用。
 */
static HYD_BOOL HYD_RbfPidConfigMatches(const HYD_PressureControllerState* state,
                                        const HYD_PressureResolvedConfig* config,
                                        const HYD_MotionSegment* segment)
{
    const RBF_PID_Handle* pid;
    float pressureScale;
    float k;
    int dampDisabled;
    RBF_PID_ControlMode targetMode;

    if (state == NULL || config == NULL || !state->rbfInitialized) {
        return HYD_FALSE;
    }

    pid = &state->rbfPid;

    if ((float)config->outputMin != pid->output_min_flow) return HYD_FALSE;
    if ((float)config->outputMax != pid->output_max_flow) return HYD_FALSE;

    if (fabs((double)((float)config->rbf.minKp - pid->min_KP)) > HYD_RBF_CFG_EPS) return HYD_FALSE;
    if (fabs((double)((float)config->rbf.maxKp - pid->max_KP)) > HYD_RBF_CFG_EPS) return HYD_FALSE;
    if (fabs((double)((float)config->rbf.minKi - pid->min_KI)) > HYD_RBF_CFG_EPS) return HYD_FALSE;
    if (fabs((double)((float)config->rbf.maxKi - pid->max_KI)) > HYD_RBF_CFG_EPS) return HYD_FALSE;
    if (fabs((double)((float)config->rbf.minKd - pid->min_KD)) > HYD_RBF_CFG_EPS) return HYD_FALSE;
    if (fabs((double)((float)config->rbf.maxKd - pid->max_KD)) > HYD_RBF_CFG_EPS) return HYD_FALSE;
    if (fabs((double)((float)config->rbf.etaW - pid->eta_w)) > HYD_RBF_CFG_EPS) return HYD_FALSE;
    if (fabs((double)((float)config->rbf.etaC - pid->eta_c)) > HYD_RBF_CFG_EPS) return HYD_FALSE;
    if (fabs((double)((float)config->rbf.etaB - pid->eta_b)) > HYD_RBF_CFG_EPS) return HYD_FALSE;
    if (fabs((double)((float)config->rbf.etaP - pid->eta_p)) > HYD_RBF_CFG_EPS) return HYD_FALSE;
    if (fabs((double)((float)config->rbf.etaI - pid->eta_i)) > HYD_RBF_CFG_EPS) return HYD_FALSE;
    if (fabs((double)((float)config->rbf.etaD - pid->eta_d)) > HYD_RBF_CFG_EPS) return HYD_FALSE;

    dampDisabled = (config->rbf.disablePressureAccelFeedforward > 0.0) ? 1 : 0;
    if ((dampDisabled != 0) == (pid->pressure_vel_damp_enabled)) return HYD_FALSE;

    pressureScale = (float)HYD_ResolvePressureNormalizationScale(segment);
    if (fabs((double)(pressureScale - pid->pressure_normalization_scale)) > HYD_RBF_CFG_EPS) return HYD_FALSE;

    k = (segment != NULL && segment->systemGain > 0.0) ? (float)segment->systemGain : 0.0f;
    if (fabs((double)(k - pid->K)) > HYD_RBF_CFG_EPS) return HYD_FALSE;

    targetMode = (config->strategy == HYD_PRESSURE_CONTROLLER_RBF_PI) ?
                 RBF_PID_CONTROL_MODE_PI : RBF_PID_CONTROL_MODE_PID;
    if (targetMode != pid->control_mode) return HYD_FALSE;

    return HYD_TRUE;
}

/*
 * RBF 配置下发（P1-7）：
 * - forceApply=HYD_TRUE（段切换/跟踪请求/首次初始化）：无条件全量下发；
 * - forceApply=HYD_FALSE：先做配置指纹比较，未变化则跳过 setter 块，
 *   仅保留 EnsureRbfPidInitialized 的量程刷新（成本低且必须每拍跟进）。
 */
static void HYD_ApplyRbfPidConfig(HYD_PressureControllerState* state,
                                  const HYD_PressureResolvedConfig* config,
                                  const HYD_MotionSegment* segment,
                                  HYD_REAL flowToPumpSpeedGain,
                                  HYD_REAL pumpSpeedLimit,
                                  HYD_REAL systemGainBarPerRpm,
                                  HYD_BOOL forceApply)
{
    HYD_REAL pressureScale;
    HYD_PressureResolvedConfig effectiveConfig;
    HYD_BOOL wasRbfInitialized;

    if (state == NULL || config == NULL) return;

    effectiveConfig = *config;
    if (segment != NULL) {
        if (state->rbfDebugGainOverrideMask & HYD_RBF_GAIN_OVERRIDE_KP) {
            effectiveConfig.rbf.minKp = segment->pressureKp *
                ((HYD_REAL)1.0 - (HYD_REAL)HYD_RBF_DEBUG_GAIN_WINDOW_RATIO);
            effectiveConfig.rbf.maxKp = segment->pressureKp *
                ((HYD_REAL)1.0 + (HYD_REAL)HYD_RBF_DEBUG_GAIN_WINDOW_RATIO);
        }
        if (state->rbfDebugGainOverrideMask & HYD_RBF_GAIN_OVERRIDE_KI) {
            effectiveConfig.rbf.minKi = segment->pressureKi *
                ((HYD_REAL)1.0 - (HYD_REAL)HYD_RBF_DEBUG_GAIN_WINDOW_RATIO);
            effectiveConfig.rbf.maxKi = segment->pressureKi *
                ((HYD_REAL)1.0 + (HYD_REAL)HYD_RBF_DEBUG_GAIN_WINDOW_RATIO);
        }
        if (state->rbfDebugGainOverrideMask & HYD_RBF_GAIN_OVERRIDE_KD) {
            effectiveConfig.rbf.minKd = segment->pressureKd *
                ((HYD_REAL)1.0 - (HYD_REAL)HYD_RBF_DEBUG_GAIN_WINDOW_RATIO);
            effectiveConfig.rbf.maxKd = segment->pressureKd *
                ((HYD_REAL)1.0 + (HYD_REAL)HYD_RBF_DEBUG_GAIN_WINDOW_RATIO);
        }
    }
    config = &effectiveConfig;

    wasRbfInitialized = state->rbfInitialized;
    HYD_EnsureRbfPidInitialized(state, config->samplingPeriod, config->outputMax,
                                flowToPumpSpeedGain, pumpSpeedLimit);

    /* A PLC debug window is centered on the segment gain. If the controller
     * is reinitialized after the active source segment is reloaded, restore
     * that center instead of starting from RBF_PID_Init's default gain. */
    if (!wasRbfInitialized && segment != NULL) {
        if (HYD_IsCenteredDebugGainWindow(segment->pressureKp,
                                          segment->pressureRbfConfig.minKp,
                                          segment->pressureRbfConfig.maxKp)) {
            state->rbfPid.KP = (float)segment->pressureKp;
        }
        if (HYD_IsCenteredDebugGainWindow(segment->pressureKi,
                                          segment->pressureRbfConfig.minKi,
                                          segment->pressureRbfConfig.maxKi)) {
            state->rbfPid.KI = (float)segment->pressureKi;
        }
        if (HYD_IsCenteredDebugGainWindow(segment->pressureKd,
                                          segment->pressureRbfConfig.minKd,
                                          segment->pressureRbfConfig.maxKd)) {
            state->rbfPid.KD = (float)segment->pressureKd;
            state->rbfPid.pid_mode_kd = (float)segment->pressureKd;
        }
    }

    /* A prior config refresh may already have clamped the live gain to the
     * built-in defaults. Restore the latest debug value before applying the
     * persistent debug window; gains still adapt normally inside that window. */
    if (segment != NULL &&
        (state->rbfDebugGainOverrideMask & HYD_RBF_GAIN_OVERRIDE_KP) &&
        (!wasRbfInitialized || !isfinite(state->rbfPid.KP) ||
         state->rbfPid.KP < (float)config->rbf.minKp ||
         state->rbfPid.KP > (float)config->rbf.maxKp)) {
        state->rbfPid.KP = (float)segment->pressureKp;
    }
    if (segment != NULL &&
        (state->rbfDebugGainOverrideMask & HYD_RBF_GAIN_OVERRIDE_KI) &&
        (!wasRbfInitialized || !isfinite(state->rbfPid.KI) ||
         state->rbfPid.KI < (float)config->rbf.minKi ||
         state->rbfPid.KI > (float)config->rbf.maxKi)) {
        state->rbfPid.KI = (float)segment->pressureKi;
    }
    if (segment != NULL &&
        (state->rbfDebugGainOverrideMask & HYD_RBF_GAIN_OVERRIDE_KD) &&
        (!wasRbfInitialized || !isfinite(state->rbfPid.KD) ||
         state->rbfPid.KD < (float)config->rbf.minKd ||
         state->rbfPid.KD > (float)config->rbf.maxKd)) {
        state->rbfPid.KD = (float)segment->pressureKd;
        state->rbfPid.pid_mode_kd = (float)segment->pressureKd;
    }

    if (!forceApply && HYD_RbfPidConfigMatches(state, config, segment)) {
        return;
    }

    state->rbfPid.output_min_flow = (float)config->outputMin;
    state->rbfPid.output_max_flow = (float)config->outputMax;

    RBF_PID_SetParamLimits(&state->rbfPid,
                           (float)config->rbf.minKp, (float)config->rbf.maxKp,
                           (float)config->rbf.minKi, (float)config->rbf.maxKi,
                           (float)config->rbf.minKd, (float)config->rbf.maxKd);

    RBF_PID_SetLearningRates(&state->rbfPid,
                             (float)config->rbf.etaW, (float)config->rbf.etaC,
                             (float)config->rbf.etaB, (float)config->rbf.etaP,
                             (float)config->rbf.etaI, (float)config->rbf.etaD);

    RBF_PID_SetControlMode(&state->rbfPid,
                           config->strategy == HYD_PRESSURE_CONTROLLER_RBF_PI ?
                           RBF_PID_CONTROL_MODE_PI : RBF_PID_CONTROL_MODE_PID);

    /* P1-5：速度阻尼配置（原加速度前馈调用已删除） */
    RBF_PID_SetPressureVelocityDamping(&state->rbfPid,
        config->rbf.disablePressureAccelFeedforward > 0.0 ?
        0.0f : (float)RBF_PID_DEFAULT_PRESSURE_VEL_DAMP_GAIN);

    /* v3.2：flow_normalization_scale 兼作辨识器 x[0]=u 的归一化标尺 */
    RBF_PID_SetFlowNormalization(&state->rbfPid,
        (float)HYD_ResolvePositiveOrDefault(config->outputMax,
                                            (HYD_REAL)state->rbfPid.fMaxFlow));

    state->rbfPid.KP = (float)HYD_ClampReal((HYD_REAL)state->rbfPid.KP,
                                            config->rbf.minKp, config->rbf.maxKp);
    state->rbfPid.KI = (float)HYD_ClampReal((HYD_REAL)state->rbfPid.KI,
                                            config->rbf.minKi, config->rbf.maxKi);
    state->rbfPid.KD = (float)HYD_ClampReal((HYD_REAL)state->rbfPid.KD,
                                            config->rbf.minKd, config->rbf.maxKd);
    state->rbfPid.pid_mode_kd = state->rbfPid.KD;

    if (config->strategy == HYD_PRESSURE_CONTROLLER_RBF_PI) {
        state->rbfPid.KD = 0.0f;
    }

    pressureScale = HYD_ResolvePressureNormalizationScale(segment);
    RBF_PID_SetPressureNormalization(&state->rbfPid, (float)pressureScale);

    if (systemGainBarPerRpm > 0.0 && flowToPumpSpeedGain > 0.0) {
        RBF_PID_SetGainCompensation(&state->rbfPid,
                                    (float)(systemGainBarPerRpm * flowToPumpSpeedGain));
    } else if (segment != NULL && segment->systemGain > 0.0) {
        RBF_PID_SetGainCompensation(&state->rbfPid, (float)segment->systemGain);
    } else {
        RBF_PID_SetGainCompensation(&state->rbfPid, 0.0f);
    }
}

/*
 * RBF 状态同步（P0-1 核心修改）：
 * - 使用 RBF_PID_SoftReset 替代 RBF_PID_Reset：仅复位控制器运行状态，
 *   保留 RBF 网络权值与自适应增益 → 跨段、跨模次学习保持；
 *
 * v3.2 P0 修复：
 * - F1 前馈链路接通（种子）：SoftReset 清零 feedforward_flow/prev，
 *   此处将两者同置当前前馈值 → 同步拍 ff_delta = 0，无虚假前馈阶跃；
 * - F3 双重死区治理：置位外层死区接管（内层误差死区旁路），
 *   段配置死区成为全链路唯一死区（标志持久，随句柄保存）。
 */
static void HYD_SynchronizeRbfPidState(HYD_PressureControllerState* state,
                                       HYD_REAL trackedOutputFlow,
                                       HYD_REAL targetPressure,
                                       HYD_REAL measuredPressure,
                                       HYD_REAL feedforwardFlow,
                                       const HYD_PressureResolvedConfig* config,
                                       const HYD_MotionSegment* segment,
                                       HYD_REAL flowToPumpSpeedGain,
                                       HYD_REAL pumpSpeedLimit,
                                       HYD_REAL systemGainBarPerRpm)
{
    HYD_REAL seededFlow;
    HYD_REAL error;

    if (state == NULL || config == NULL) return;

    RBF_PID_SoftReset(&state->rbfPid);
    HYD_ApplyRbfPidConfig(state, config, segment, flowToPumpSpeedGain,
                          pumpSpeedLimit, systemGainBarPerRpm, HYD_TRUE);

    /* P0-F3：段配置死区为唯一死区——内层误差死区旁路 */
    RBF_PID_SetExternalDeadbandEnabled(&state->rbfPid, true);

    /* P0-F1：前馈链路接通（Synchronize 种子）——
       ff 与 ff_prev 同置当前值，首拍 ff_delta = 0 */
    state->rbfPid.feedforward_flow = (float)feedforwardFlow;
    state->rbfPid.feedforward_flow_prev = (float)feedforwardFlow;

    seededFlow = HYD_ClampReal(trackedOutputFlow, config->outputMin, config->outputMax);
    error = targetPressure - measuredPressure;

    state->rbfPid.Output = (float)seededFlow;
    state->rbfPid.u_prev = (float)seededFlow;
    state->rbfPid.P_set = (float)targetPressure;
    state->rbfPid.P_actual = (float)measuredPressure;
    state->rbfPid.Error = (float)error;
    state->rbfPid.du = 0.0f;
    state->rbfPid.du_prev = 0.0f;
    state->rbfPid.e_prev1 = (float)error;
    state->rbfPid.e_prev2 = (float)error;
    state->rbfPid.y_prev1 = (float)measuredPressure;
    state->rbfPid.y_prev2 = (float)measuredPressure;
    state->rbfPid.fLastActPress = (float)measuredPressure;
    state->rbfPid.fLastActPress2 = (float)measuredPressure;
    state->rbfPid.last_ref = (float)targetPressure;
    state->rbfPid.output_saturated = false;
}

/* ---- 模型路径（spec 2026-11-23 §4.3–§4.5）：Kq > 0 且策略不是 RBF ---- */

static HYD_BOOL HYD_IsModelPathActive(const HYD_PressureResolvedConfig* config,
                                      const HYD_PressureControllerInput* input)
{
    return config->strategy != HYD_PRESSURE_CONTROLLER_RBF_PID &&
           config->strategy != HYD_PRESSURE_CONTROLLER_RBF_PI &&
           isfinite(input->kqBarPerSecRpm) && input->kqBarPerSecRpm > 0.0 &&
           isfinite(input->flowToPumpSpeedGain) && input->flowToPumpSpeedGain > 0.0;
}

HYD_REAL HYD_PressureController_HoldFlow(HYD_REAL pressure,
                                         HYD_REAL ksysBarPerRpm,
                                         HYD_REAL flowToPumpSpeedGain)
{
    if (!isfinite(ksysBarPerRpm) || !(ksysBarPerRpm > 0.0) ||
        !isfinite(flowToPumpSpeedGain) || !(flowToPumpSpeedGain > 0.0)) {
        return 0.0;
    }
    return pressure / (ksysBarPerRpm * flowToPumpSpeedGain);
}

/* Qff = ṙ/Kq_f + r/R_f, Kq_f = Kq·G, R_f = ksys·G (ksys = 0 drops the leak term). */
static HYD_REAL HYD_ResolveModelFeedforward(const HYD_PressureControllerInput* input)
{
    HYD_REAL gain = input->flowToPumpSpeedGain;

    return input->targetPressureRate / (input->kqBarPerSecRpm * gain) +
           HYD_PressureController_HoldFlow(input->targetPressure,
                                           input->systemGainBarPerRpm, gain);
}

/* Returns the reference from HYD_PRESSURE_REF_DELAY_SAMPLES scans ago. The
 * first call of a segment fills the line with the current reference. */
static HYD_REAL HYD_DelayReference(HYD_PressureControllerState* state, HYD_REAL reference)
{
    HYD_REAL delayed;
    unsigned int index;

    if (!state->referenceDelayPrimed) {
        for (index = 0U; index < (unsigned int)HYD_PRESSURE_REF_DELAY_SAMPLES; ++index) {
            state->referenceDelay[index] = reference;
        }
        state->referenceDelayIndex = 0U;
        state->referenceDelayPrimed = HYD_TRUE;
    }

    delayed = state->referenceDelay[state->referenceDelayIndex];
    state->referenceDelay[state->referenceDelayIndex] = reference;
    state->referenceDelayIndex = (HYD_UINT8)
        ((state->referenceDelayIndex + 1U) % (unsigned int)HYD_PRESSURE_REF_DELAY_SAMPLES);
    return delayed;
}

/* ---- 推进/交接（spec 2026-12-05 §4.1） ---- */

#define HYD_PUSH_DT ((HYD_REAL)HYD_DEFAULT_RBF_PID_SAMPLING_PERIOD)
#define HYD_PUSH_TD (HYD_PUSH_DT * (HYD_REAL)HYD_PRESSURE_REF_DELAY_SAMPLES)

/* Pressure the seeded reference still needs to stop at the target. */
static HYD_REAL HYD_PushBrakeDistance(HYD_REAL rate)
{
    return rate * HYD_PUSH_TD +
           rate * rate * (0.5f / HYD_THRESH_PRESSURE_PUSH_BRAKE_DECEL) +
           HYD_THRESH_PRESSURE_PUSH_MARGIN_BAR;
}

static void HYD_CancelFlowStepTracking(HYD_PressureFlowStepState* step)
{
    step->trackLeft = 0U;
    step->gap = 0.0f;
}

/* Capture the executable difference once. A positive term may only retain
 * flow while the clamp is still closing and pressure is falling behind. */
static HYD_REAL HYD_FlowStepTracking(HYD_PressureControllerState* state, HYD_REAL measured,
                                     HYD_REAL baseFlow, HYD_REAL cap, HYD_REAL gain)
{
    HYD_PressureFlowStepState* step = &state->flowStep;
    HYD_REAL headroom, term;

    if (step->capReduced || step->reconnect || step->wasLimited || state->reliefActive ||
        step->preRequest != step->lastApplied || !(gain > 0.0f)) {
        HYD_CancelFlowStepTracking(step);
        return 0.0f;
    }
    headroom = HYD_ClampReal(step->preRequest, 0.0f, cap) - HYD_ClampReal(baseFlow, 0.0f, cap);
    if (step->trackLeft == HYD_CLAMP_TRACK_SCANS) step->gap = headroom;
    term = step->gap * step->trackLeft / HYD_CLAMP_TRACK_SCANS;
    if (--step->trackLeft == 0U) step->gap = 0.0f;

    if (!(baseFlow > 0.0f)) return 0.0f;
    if (term <= 0.0f) return term < -baseFlow ? -baseFlow : term;
    /* Positive tracking requires pushRate <= 0, so D(max(rate, 0)) = D(0).
     * UpdateReliefState has already stored this scan's profiled reference. */
    if (step->reverseMotion || !(state->pushRate <= 0.0f) || !(headroom > 0.0f) ||
        !(measured < state->previousTargetPressure) ||
        !(step->target - measured > HYD_PushBrakeDistance(0.0f))) return 0.0f;
    return term < headroom ? term : headroom;
}

static void HYD_StopPush(HYD_PressureControllerState* state)
{
    state->pushActive = HYD_FALSE;
    state->pushLagCount = 0U;
    state->flowStep.recovering = state->flowStep.recoveryPending = HYD_FALSE;
    state->flowStep.gentleRecovery = HYD_FALSE;
}

/* Require a measured crossing before counting consecutive in-pressure scans.
 * An unchanged cap records stable history but never inhibits legacy push. */
static void HYD_UpdateClampHold(HYD_PressureControllerState* state,
                                const HYD_PressureControllerInput* input)
{
    HYD_PressureFlowStepState* step = &state->flowStep;
    if (!step->valid) return;
    if (input->measuredPressure >= step->target) step->reached = true;
    if (state->reliefActive && step->active) {
        HYD_StopPush(state);
        HYD_CancelFlowStepTracking(step);
        step->reconnect = true;
    }
    if (!step->reached || state->pushActive || state->reliefActive ||
        input->targetPressure != step->target || fabs(input->measuredPressure - step->target) >= 0.5f) {
        step->stableScans = 0U;
    } else if (step->stableScans < HYD_CLAMP_STABLE_SCANS) {
        if (++step->stableScans == HYD_CLAMP_STABLE_SCANS) {
            step->settled = true;
            step->rising = false;
            HYD_CancelFlowStepTracking(step);
        }
    }
}

/* Motion flow feed (docs/data_deg/bug3/105_PI低压模保提速方案.md §3): while the
 * axis moves along its drive direction below the push gate, a share s of the
 * room between the model feedforward and the flow cap is fed forward, so free
 * motion runs at the segment flow and the pressure acts as a limit. s drops to
 * 0 in the scan the predicted pressure P + max(dP/dt, 0)·Td passes
 * T − HYD_THRESH_PRESSURE_MOTION_MARGIN_BAR. A tracking scan seeds s from the
 * tracked flow (bumpless entry from motion). Returns the feed flow [L/min]. */
static HYD_REAL HYD_ResolveMotionFeed(const HYD_MotionSegment* segment,
                                      HYD_PressureControllerState* state,
                                      const HYD_PressureControllerInput* input,
                                      HYD_REAL modelFeedforward,
                                      HYD_REAL outputMax,
                                      HYD_BOOL trackingRequested,
                                      HYD_REAL trackedOutputFlow,
                                      HYD_REAL dt)
{
    HYD_REAL target = segment->targetPressure;
    HYD_REAL room = outputMax - modelFeedforward;
    HYD_REAL rate = (state->pushRate > 0.0f) ? state->pushRate : 0.0f;
    HYD_REAL step = dt / HYD_THRESH_PRESSURE_MOTION_RAMP_S;

    if (!(input->motionFeedMinVelocity > 0.0f) || !(input->motionFeedMaxTarget > 0.0f) ||
        !(target < input->motionFeedMaxTarget) || state->pushActive || state->reliefActive ||
        !(room > 0.0f) ||
        !(input->measuredPressure + rate * HYD_PUSH_TD <=
          target - HYD_THRESH_PRESSURE_MOTION_MARGIN_BAR)) {
        state->motionShare = 0.0f;
        return 0.0f;
    }
    if (input->drivenVelocity >= input->motionFeedMinVelocity) {
        if (trackingRequested) {
            HYD_REAL seed = HYD_ClampReal((trackedOutputFlow - modelFeedforward) / room, 0.0, 1.0);
            if (seed > state->motionShare) state->motionShare = seed;
        }
        state->motionShare += step;
    } else {
        state->motionShare -= step;
    }
    state->motionShare = HYD_ClampReal(state->motionShare, 0.0, 1.0);
    return state->motionShare * room;
}

HYD_BOOL HYD_PressureController_ResolveRateLimits(HYD_REAL kqBarPerSecRpm,
                                                  HYD_REAL ksysBarPerRpm,
                                                  HYD_REAL flowToPumpSpeedGain,
                                                  HYD_REAL targetPressure,
                                                  HYD_REAL outputMax,
                                                  HYD_REAL reliefFlow,
                                                  HYD_REAL* riseRate,
                                                  HYD_REAL* fallRate)
{
    HYD_REAL kqFlow;
    HYD_REAL holdFlow = 0.0;
    HYD_REAL minimumFlow;
    HYD_REAL riseFlow;
    HYD_REAL fallFlow;

    if (riseRate == NULL || fallRate == NULL) return HYD_FALSE;
    *riseRate = 0.0;
    *fallRate = 0.0;
    if (!isfinite(kqBarPerSecRpm) || kqBarPerSecRpm <= 0.0 ||
        !isfinite(flowToPumpSpeedGain) || flowToPumpSpeedGain <= 0.0 ||
        !isfinite(outputMax) || outputMax <= 0.0) {
        return HYD_FALSE;
    }

    kqFlow = kqBarPerSecRpm * flowToPumpSpeedGain;
    if (isfinite(ksysBarPerRpm) && ksysBarPerRpm > 0.0 &&
        isfinite(targetPressure) && targetPressure > 0.0) {
        holdFlow = targetPressure / (ksysBarPerRpm * flowToPumpSpeedGain);
    }
    minimumFlow = HYD_THRESH_PRESSURE_PROFILE_MIN_FLOW_RATIO * outputMax;
    riseFlow = outputMax - holdFlow;
    fallFlow = (isfinite(reliefFlow) ? fabs(reliefFlow) : 0.0) + holdFlow;
    if (riseFlow < minimumFlow) riseFlow = minimumFlow;
    if (fallFlow < minimumFlow) fallFlow = minimumFlow;

    *riseRate = HYD_THRESH_PRESSURE_PROFILE_RATE_MARGIN * kqFlow * riseFlow;
    *fallRate = HYD_THRESH_PRESSURE_PROFILE_RATE_MARGIN * kqFlow * fallFlow;
    return HYD_TRUE;
}

void HYD_PressureController_ClearState(HYD_PressureControllerState* state)
{
    if (state == NULL) return;
    memset(state, 0, sizeof(*state));
    state->activeStrategy = HYD_PRESSURE_CONTROLLER_NONE;
    state->flowStep.reverseMotion = true;
}

void HYD_PressureController_InitState(HYD_PressureControllerState* state,
                                      HYD_REAL initialPressure,
                                      HYD_REAL initialOutputFlow,
                                      HYD_TIME timestamp)
{
    if (state == NULL) return;

    HYD_PressureController_ClearState(state);
    state->initialized = true;
    state->trackingRequested = false;
    state->previousFilteredPressure = initialPressure;
    state->previousFilteredPressureRate = 0.0;
    state->previousOutput = initialOutputFlow;
    state->previousTimestamp = timestamp;
    state->previousTargetPressure = 0.0;
    state->targetPressureInitialized = HYD_FALSE;
    state->reliefActive = HYD_FALSE;
}

void HYD_PressureController_RequestTracking(HYD_PressureControllerState* state, HYD_REAL trackedOutputFlow)
{
    if (state == NULL) return;
    state->previousOutput = trackedOutputFlow;
    state->trackingRequested = true;
}

HYD_BOOL HYD_PressureController_IsZeroTargetActive(const HYD_PressureControllerState* state)
{
    return state != NULL && state->zeroDumpPhase != HYD_PRESSURE_DUMP_IDLE;
}

void HYD_PressureController_ConfigureNotch(HYD_PressureControllerState* state,
                                           HYD_REAL centerHz, HYD_REAL initialPressure)
{
    if (state == NULL) return;
    HYD_NotchFilter_Init(&state->notch, centerHz, (HYD_REAL)HYD_DEFAULT_RBF_PID_SAMPLING_PERIOD);
    HYD_NotchFilter_Reset(&state->notch, initialPressure);
}

HYD_REAL HYD_PressureController_PrepareFlowStep(
    HYD_PressureControllerState* state, HYD_REAL target, HYD_REAL rawCap,
    HYD_REAL hardCap, HYD_REAL lastApplied, HYD_REAL gain, HYD_BOOL eligible)
{
    HYD_PressureFlowStepState* step = &state->flowStep;
    HYD_BOOL dropping = (step->active || step->reconnect) && target < step->target;

    /* Even a drop below the high-pressure gate needs one no-growth scan. */
    if ((!eligible && !dropping) || !(gain > 0.0f) || !isfinite(gain)) {
        if (step->valid) memset(step, 0, sizeof(*step));
        return hardCap;
    }
    if (!step->valid || target != step->target) {
        memset(step, 0, sizeof(*step));
        step->reverseMotion = true;
        step->valid = eligible;
        step->target = target;
        step->admitted = hardCap;
        if (dropping) {
            /* A lower target must requalify for push from the new reference. */
            HYD_StopPush(state);
            step->capReduced = step->reconnect = true;
        }
    } else {
        step->sawPush |= state->pushActive;
        step->capReduced = (step->active || step->reconnect) && hardCap < step->hardCap;
        if (step->sawPush && !step->settled && rawCap > step->rawCap && hardCap > step->hardCap) {
            if (!step->rising) {
                step->admitted = HYD_ClampReal(step->preRequest, 0.0f, step->hardCap);
            }
            step->active = step->rising = true;
        }
        if (step->capReduced) {
            if (step->admitted > hardCap) step->admitted = hardCap;
            HYD_CancelFlowStepTracking(step);
        } else if (step->rising) {
            if (!state->reliefActive) {
                step->admitted += (HYD_REAL)HYD_CLAMP_RISE_RPM_S * HYD_PUSH_DT / gain;
                if (step->admitted > hardCap) step->admitted = hardCap;
            }
        } else {
            step->admitted = hardCap;
        }
    }
    step->rawCap = rawCap;
    step->hardCap = hardCap;
    step->lastApplied = lastApplied > 0.0f ? lastApplied : 0.0f;
    return step->admitted;
}

void HYD_PressureController_UpdatePush(HYD_PressureControllerState* state,
                                       const HYD_PressurePushInput* input,
                                       HYD_PressurePushOutput* output)
{
    HYD_REAL pressure;
    HYD_REAL target;
    HYD_REAL rate;
    HYD_REAL room;
    HYD_PressureFlowStepState* step;
    unsigned int index;

    if (output == NULL) return;
    output->action = HYD_PRESSURE_PUSH_NONE;
    output->seedPressure = 0.0f;
    output->seedRate = 0.0f;
    if (state == NULL || input == NULL) return;

    step = &state->flowStep;
    pressure = input->measuredPressure;
    target = input->targetPressure;
    if (!state->initialized || !isfinite(pressure) || !isfinite(target)) {
        HYD_StopPush(state);
        state->pushRate = 0.0f;
        return;
    }
    /* Push-only rate: Execute leaves the last scan's pressure in previousFilteredPressure. */
    state->pushRate += HYD_THRESH_PRESSURE_PUSH_RATE_ALPHA *
        ((pressure - state->previousFilteredPressure) * (1.0f / HYD_PUSH_DT) - state->pushRate);
    if (step->active && !state->pushActive && pressure > step->peakPressure) {
        step->peakPressure = pressure;
    }
    if (!input->allowed || !(input->minTargetPressure > 0.0f) ||
        target < input->minTargetPressure ||
        target < HYD_THRESH_PRESSURE_ZERO_TARGET_BAR || target < pressure || state->reliefActive) {
        HYD_StopPush(state);
        return;
    }

    rate = (state->pushRate > 0.0f) ? state->pushRate : 0.0f;
    room = target - pressure;
    output->seedRate = rate;
    if (!state->pushActive) {
        HYD_BOOL raised = input->targetRaised && !step->active;
        HYD_BOOL lagging = (input->referencePressure - pressure > HYD_THRESH_PRESSURE_PUSH_LAG_BAR) &&
                           (state->pushRate < HYD_THRESH_PRESSURE_PUSH_STALL_RATE);
        if (!lagging) {
            state->pushLagCount = 0U;
        } else if (state->pushLagCount < 255U) {
            ++state->pushLagCount;
        }
        if ((!raised && state->pushLagCount < (HYD_UINT8)HYD_THRESH_PRESSURE_PUSH_DWELL_SCANS) ||
            !(room > HYD_PushBrakeDistance(rate))) {
            return;
        }
        if (step->active) {
            if (step->settled || step->exhausted) return;
            if (step->recoveries >= HYD_CLAMP_MAX_RECOVERIES ||
                step->recoveryScans >= HYD_CLAMP_RECOVERY_SCANS) {
                step->exhausted = true;
                return;
            }
            HYD_CancelFlowStepTracking(step);
            /* Latch only at re-entry. A real pressure collapse warrants a
             * gentler recovery than a reference outrunning the measurement. */
            step->gentleRecovery = step->peakPressure - pressure >=
                HYD_THRESH_PRESSURE_PUSH_LAG_BAR + HYD_THRESH_PRESSURE_PUSH_MARGIN_BAR;
            step->recoveryPending = true;
        }
        state->pushActive = HYD_TRUE;
        state->pushLagCount = 0U;
    } else if (room <= HYD_PushBrakeDistance(rate) ||
               (step->recovering && step->recoveryScans >= HYD_CLAMP_RECOVERY_SCANS)) {
        /* Handover: lead the reference by the loop delay Td and fill the delay
         * line along the measured slope, oldest entry = P. The delayed
         * reference then starts at P with slope v and the PI sees no error
         * step (spec 2026-12-05 §4.1, rev 2). */
        HYD_StopPush(state);
        output->action = HYD_PRESSURE_PUSH_HANDOVER;
        if (step->active) {
            step->peakPressure = pressure;
            step->trackLeft = HYD_CLAMP_TRACK_SCANS;
            step->gap = 0.0f;
        }
        output->seedPressure = (pressure + rate * HYD_PUSH_TD < target)
            ? pressure + rate * HYD_PUSH_TD : target;
        for (index = 0U; index < (unsigned int)HYD_PRESSURE_REF_DELAY_SAMPLES; ++index) {
            HYD_REAL reference = pressure + rate * HYD_PUSH_DT * (HYD_REAL)index;
            state->referenceDelay[index] = (reference < target) ? reference : target;
        }
        state->referenceDelayIndex = 0U;
        state->referenceDelayPrimed = HYD_TRUE;
        return;
    }
    output->action = HYD_PRESSURE_PUSH_ACTIVE;
    output->seedPressure = pressure;
    /* Execute refills the delay line from the tracked reference, and the
     * reference stepping down to P is not a target drop for relief. */
    state->referenceDelayPrimed = HYD_FALSE;
    state->previousTargetPressure = pressure;
}

/* Target 0 (docs/data_deg/inject-org-1126, 2026-11-30): release at the full
 * relief flow regardless of the reference profile and the strategy, fade out
 * below HYD_THRESH_PRESSURE_DUMP_END_BAR, then hold 0 until the pressure rises
 * above HYD_THRESH_PRESSURE_DUMP_REARM_BAR. The integral is held at 0, so the
 * next build-up does not start against a wound-up reverse integral. Leaving
 * target 0 refills the reference delay line from the new reference; adaptive
 * strategies re-seed from the last output through tracking. Returns true
 * when the scan is handled. */
static HYD_BOOL HYD_ExecuteZeroTargetDump(const HYD_MotionSegment* segment,
                                         HYD_PressureControllerState* state,
                                         const HYD_PressureControllerInput* input,
                                         HYD_PressureControllerOutput* output)
{
    const HYD_PressureStrategySpec* spec = HYD_ResolvePressureStrategySpec(segment);
    HYD_REAL pressure = input->measuredPressure;
    HYD_REAL reliefFlow;
    HYD_REAL capability;
    HYD_REAL outputFlow = 0.0;
    HYD_BOOL releasing;

    if (!(segment->targetPressure < HYD_THRESH_PRESSURE_ZERO_TARGET_BAR) ||
        !isfinite(pressure)) {
        if (state->zeroDumpPhase != HYD_PRESSURE_DUMP_IDLE) {
            state->zeroDumpPhase = HYD_PRESSURE_DUMP_IDLE;
            state->zeroDumpScale = 0.0;
            state->referenceDelayPrimed = HYD_FALSE;
            state->reliefActive = HYD_FALSE;
            state->targetPressureInitialized = HYD_FALSE;
            state->trackingRequested = spec->adaptive ? HYD_TRUE : HYD_FALSE;
        }
        return HYD_FALSE;
    }

    switch (state->zeroDumpPhase) {
    case HYD_PRESSURE_DUMP_IDLE:
        state->zeroDumpScale = 1.0;
        state->zeroDumpPhase = (pressure > HYD_THRESH_PRESSURE_DUMP_END_BAR)
            ? HYD_PRESSURE_DUMP_RUNNING : HYD_PRESSURE_DUMP_DONE;
        break;
    case HYD_PRESSURE_DUMP_RUNNING:
        if (pressure <= HYD_THRESH_PRESSURE_DUMP_END_BAR) {
            state->zeroDumpPhase = HYD_PRESSURE_DUMP_FADING;
        }
        break;
    case HYD_PRESSURE_DUMP_DONE:
        if (pressure > HYD_THRESH_PRESSURE_DUMP_REARM_BAR) {
            state->zeroDumpPhase = HYD_PRESSURE_DUMP_RUNNING;
            state->zeroDumpScale = 1.0;
        }
        break;
    default:
        break;
    }
    if (state->zeroDumpPhase == HYD_PRESSURE_DUMP_FADING) {
        state->zeroDumpScale -= (HYD_REAL)HYD_DEFAULT_RBF_PID_SAMPLING_PERIOD /
                                HYD_THRESH_PRESSURE_DUMP_FADE_S;
        if (state->zeroDumpScale <= 1.0e-6) {
            state->zeroDumpScale = 0.0;
            state->zeroDumpPhase = HYD_PRESSURE_DUMP_DONE;
        }
    }

    reliefFlow = (isfinite(input->outputMin) && input->outputMin < 0.0) ? input->outputMin : 0.0;
    capability = HYD_ResolvePumpCapabilityMin(input);
    if (reliefFlow < capability) reliefFlow = capability;
    releasing = state->zeroDumpPhase == HYD_PRESSURE_DUMP_RUNNING ||
                state->zeroDumpPhase == HYD_PRESSURE_DUMP_FADING;
    if (releasing) {
        outputFlow = reliefFlow * state->zeroDumpScale;
    }

    output->appliedStrategy = spec->strategy;
    output->targetPressure = segment->targetPressure;
    output->filteredPressure = pressure;
    output->controlError = segment->targetPressure - pressure;
    output->requestedOutputMin = isfinite(input->outputMin) ? input->outputMin : 0.0;
    output->reliefPolicyMin = releasing ? reliefFlow : 0.0;
    output->pumpCapabilityMin = capability;
    output->effectiveOutputMin = releasing ? reliefFlow : 0.0;
    output->unsaturatedOutputFlow = outputFlow;
    output->outputFlow = outputFlow;
    output->reliefActive = releasing;
    output->samplingPeriod = (HYD_REAL)HYD_DEFAULT_RBF_PID_SAMPLING_PERIOD;
    output->adaptiveActive = spec->adaptive;

    state->initialized = true;
    state->integralOutput = 0.0;
    state->reliefActive = releasing;
    state->previousError = output->controlError;
    state->previousFilteredPressure = pressure;
    state->previousFilteredPressureRate = 0.0;
    state->previousOutput = outputFlow;
    state->previousTimestamp = input->timestamp;
    state->activeStrategy = spec->strategy;
    return HYD_TRUE;
}

static void HYD_WriteModelDebug(const HYD_PressureControllerInput* input,
                                HYD_REAL feedforwardFlow,
                                HYD_REAL feedbackFlow,
                                HYD_REAL rippleFlow,
                                const HYD_PressureRippleCompOutput* ripple,
                                HYD_REAL error,
                                HYD_BOOL pushing,
                                HYD_REAL motionFlow)
{
    HYD_Debug_SetValue(0U, (float)input->targetPressure);
    HYD_Debug_SetValue(1U, (float)input->targetPressureRate);
    HYD_Debug_SetValue(2U, (float)feedforwardFlow);
    HYD_Debug_SetValue(3U, (float)feedbackFlow);
    /* Slot 4: ripple flow with compensation on (parameter 39 > 0), otherwise
     * the motion flow feed (included in slot 2). */
    HYD_Debug_SetValue(4U, (input->pumpRippleOrder > 0U) ? (float)rippleFlow : (float)motionFlow);
    HYD_Debug_SetValue(5U, (float)ripple->amplitude[0]);
    /* Slot 6: second ripple amplitude with compensation on (parameter 39 > 0),
     * otherwise the push state (spec 2026-12-05 §4.4). */
    HYD_Debug_SetValue(6U, (input->pumpRippleOrder > 0U)
        ? (float)ripple->amplitude[1] : (pushing ? 1.0f : 0.0f));
    HYD_Debug_SetValue(7U, (float)error);
}

void HYD_PressureController_Execute(const HYD_MotionSegment* segment,
                                    HYD_PressureControllerState* state,
                                    const HYD_PressureControllerInput* input,
                                    HYD_PressureControllerOutput* output)
{
    HYD_PressureResolvedConfig config;
    HYD_REAL filteredPressure;
    HYD_REAL rawPressureRate;
    HYD_REAL filteredPressureRate;
    HYD_REAL error;
    HYD_REAL derivativeTerm;
    HYD_REAL proportionalTerm;
    HYD_REAL integralCandidate;
    HYD_REAL integralTerm;
    HYD_REAL trackingTerm;
    HYD_REAL unsaturatedOutput;
    HYD_REAL outputFlow;
    HYD_REAL trackedOutputFlow;
    HYD_BOOL trackingRequested;
    HYD_BOOL modelActive;
    HYD_REAL referencePressure;
    HYD_REAL feedforwardFlow;
    HYD_REAL rippleFlow = 0.0;
    HYD_PressureRippleCompOutput rippleOutput;
    HYD_REAL notchedPressure;
    HYD_REAL motionFlow = 0.0;
    HYD_BOOL wasUninitialized;

    if (output == NULL) return;

    memset(output, 0, sizeof(*output));
    memset(&rippleOutput, 0, sizeof(rippleOutput));
    output->appliedStrategy = HYD_PRESSURE_CONTROLLER_NONE;

    if (segment == NULL || state == NULL || input == NULL) return;

    wasUninitialized = !state->initialized;
    if (!state->initialized) {
        HYD_PressureController_InitState(state, input->measuredPressure,
            HYD_ClampReal(input->feedforwardFlow, input->outputMin, input->outputMax),
            input->timestamp);
    }

    /* The notch runs every scan, also while dumping or pushing, so its state
     * is current whenever the PI uses it (spec 2026-12-05 §4.2). */
    notchedPressure = HYD_NotchFilter_Step(&state->notch, input->measuredPressure);

    if (HYD_ExecuteZeroTargetDump(segment, state, input, output)) {
        HYD_CancelFlowStepTracking(&state->flowStep);
        state->motionShare = 0.0f;
        return;
    }

    HYD_UpdateReliefState(state, input);
    HYD_UpdateClampHold(state, input);
    HYD_ResolvePressureControllerConfig(segment, state, input, &config);

    /* Model path: the feedback compares against the reference delayed by the
     * loop delay, and the model feedforward replaces input->feedforwardFlow. */
    modelActive = HYD_IsModelPathActive(&config, input);
    referencePressure = modelActive ? HYD_DelayReference(state, input->targetPressure)
                                    : input->targetPressure;
    feedforwardFlow = modelActive ? HYD_ResolveModelFeedforward(input)
                                  : input->feedforwardFlow;

    /* Sensor processing already supplies filtered pressure.  Do not add a
     * second low-pass here; it would add phase lag to the 1 ms loop. */
    filteredPressure = input->measuredPressure;

    filteredPressureRate = state->previousFilteredPressureRate;
    if (config.dt > 0.0) {
        rawPressureRate = (filteredPressure - state->previousFilteredPressure) / config.dt;
        filteredPressureRate = state->previousFilteredPressureRate +
            config.derivativeFilterAlpha * (rawPressureRate - state->previousFilteredPressureRate);
    }

    /* F3：外层段死区是 RBF 分支的唯一死区（内层已旁路）；
       对非 RBF 分支此处仍为唯一死区，行为不变 */
    /* Model path: the PI error uses the notched pressure; everything else
     * (rate, relief, reported pressure) keeps the raw pressure. */
    error = HYD_ApplyPressureDeadband(
        referencePressure - (modelActive ? notchedPressure : filteredPressure), config.deadband);

    trackingRequested = state->trackingRequested ||
                        ((state->activeStrategy != HYD_PRESSURE_CONTROLLER_NONE) &&
                         (state->activeStrategy != config.strategy));

    trackedOutputFlow = HYD_ClampReal(state->previousOutput, config.outputMin, config.outputMax);

    if (modelActive) {
        motionFlow = HYD_ResolveMotionFeed(segment, state, input, feedforwardFlow,
                                           config.outputMax, trackingRequested,
                                           trackedOutputFlow, config.dt);
        feedforwardFlow += motionFlow;
    } else {
        state->motionShare = 0.0f;
    }

    output->appliedStrategy = config.strategy;
    output->targetPressure = input->targetPressure;
    output->filteredPressure = filteredPressure;
    output->filteredPressureRate = filteredPressureRate;
    output->controlError = error;
    output->feedforwardFlow = feedforwardFlow;
    output->requestedOutputMin = isfinite(input->outputMin) ? input->outputMin : 0.0;
    output->reliefPolicyMin = (state->reliefActive && !HYD_ShouldClampReverseFlow(input)) ?
                              output->requestedOutputMin : 0.0;
    output->pumpCapabilityMin = HYD_ResolvePumpCapabilityMin(input);
    output->effectiveOutputMin = config.outputMin;
    output->reliefActive = state->reliefActive;
    output->samplingPeriod = config.dt;
    output->adaptiveActive = config.strategySpec->adaptive;

    if (config.strategy == HYD_PRESSURE_CONTROLLER_RBF_PID ||
        config.strategy == HYD_PRESSURE_CONTROLLER_RBF_PI) {

        HYD_REAL effectiveTargetPressure;
        HYD_REAL rawOutputFlow;
        HYD_BOOL needsAdaptiveReset;
        HYD_BOOL internalSaturated;

        needsAdaptiveReset = !state->rbfInitialized || trackingRequested;

        if (needsAdaptiveReset) {
            /* 段切换/跟踪请求：软复位（保留网络）+ 全量配置下发 + 状态种子 */
            output->trackingApplied = true;
            HYD_SynchronizeRbfPidState(state, trackedOutputFlow,
                                       input->targetPressure, filteredPressure,
                                       input->feedforwardFlow,
                                       &config, segment,
                                       input->flowToPumpSpeedGain, input->pumpSpeedLimit,
                                       input->systemGainBarPerRpm);
        } else {
            /* 正常运行：配置指纹比较，未变化则跳过 setter 块（P1-7） */
            HYD_ApplyRbfPidConfig(state, &config, segment,
                                  input->flowToPumpSpeedGain, input->pumpSpeedLimit,
                                  input->systemGainBarPerRpm, HYD_FALSE);
        }

        /*
         * P0-F1：前馈链路接通（正常路径）——每拍在 Update 前刷新前馈状态，
         * 内层 ff_delta = ff_k − ff_{k−1} 将拍间变化透传至输出
         * （v3.1 输出公式 Output = u_prev + du + f_velfb + ff_delta 的生效前提）。
         * 同步拍已在 Synchronize 中种子，此处刷新为同值，ff_delta 保持 0。
         */
        state->rbfPid.feedforward_flow = (float)input->feedforwardFlow;

        effectiveTargetPressure = input->targetPressure -
                                  ((input->targetPressure - filteredPressure) - error);

        rawOutputFlow = (HYD_REAL)RBF_PID_Update(&state->rbfPid,
                                                 (float)effectiveTargetPressure,
                                                 (float)filteredPressure);

        internalSaturated = state->rbfPid.output_saturated;

        outputFlow = HYD_ClampReal(rawOutputFlow, config.outputMin, config.outputMax);

        /* Reverse flow is a relief-only capability.  The same state machine
         * is used by RBF and conventional PID below. */
        if (outputFlow < 0.0 &&
            (!state->reliefActive || HYD_ShouldClampReverseFlow(input))) {
            outputFlow = 0.0;
        }

        output->targetPressure = effectiveTargetPressure;
        output->feedbackFlow = rawOutputFlow - input->feedforwardFlow;
        output->unsaturatedOutputFlow = rawOutputFlow;
        output->outputFlow = outputFlow;
        output->samplingPeriod = config.samplingPeriod;
        output->adaptiveKp = (HYD_REAL)state->rbfPid.KP;
        output->adaptiveKi = (HYD_REAL)state->rbfPid.KI;
        output->adaptiveKd = (HYD_REAL)state->rbfPid.KD;
        output->adaptiveJacobian = (HYD_REAL)state->rbfPid.Jacobian;
        output->saturated = (config.strategy == HYD_PRESSURE_CONTROLLER_RBF_PI && internalSaturated) ||
                            (outputFlow != rawOutputFlow);

        state->rbfPid.output_saturated = output->saturated ? true : false;
        state->rbfPid.Output = (float)outputFlow;
        state->rbfPid.u_prev = (float)outputFlow;

        state->initialized = true;
        state->trackingRequested = false;
        state->integralOutput = 0.0;
        state->previousError = error;
        state->previousFilteredPressure = filteredPressure;
        state->previousFilteredPressureRate = filteredPressureRate;
        state->previousOutput = outputFlow;
        state->previousTimestamp = input->timestamp;
        state->activeStrategy = config.strategy;
        return;
    }

    if (modelActive && state->pushActive) {
        /* Push (spec 2026-12-05 §4.1): segment flow cap, integral held,
         * ripple learning frozen; motion_control keeps the reference on P. */
        HYD_PressureFlowStepState* step = &state->flowStep;
        outputFlow = config.outputMax;
        /* Charge only requests that survived this scan's relief decision. */
        if (step->recoveryPending) {
            step->recoveryPending = false;
            step->recovering = true;
            ++step->recoveries;
        }
        if (step->recovering) {
            HYD_REAL rate = HYD_ClampRecoveryRate(step);
            if (step->rising && rate > HYD_CLAMP_RISE_RPM_S) rate = HYD_CLAMP_RISE_RPM_S;
            HYD_REAL delta = step->capReduced ? 0.0f : rate * HYD_PUSH_DT / input->flowToPumpSpeedGain;
            HYD_REAL limit = (step->preRequest > 0.0f ? step->preRequest : 0.0f) + delta;
            if (limit > step->admitted) limit = step->admitted;
            if (outputFlow > limit) outputFlow = limit;
            if (++step->recoveryScans >= HYD_CLAMP_RECOVERY_SCANS) step->exhausted = true;
        }
        output->integralTerm = state->integralOutput;
        output->feedbackFlow = outputFlow - feedforwardFlow;
        output->unsaturatedOutputFlow = outputFlow;
        output->outputFlow = outputFlow;
        output->saturated = HYD_TRUE;
        output->referencePressureRate = input->targetPressureRate;
        if (input->rippleComp != NULL) {
            input->rippleComp->lastClipped = true;
        }
        HYD_WriteModelDebug(input, feedforwardFlow, output->feedbackFlow, 0.0f,
                            &rippleOutput, error, HYD_TRUE, motionFlow);
        state->initialized = true;
        state->trackingRequested = false;
        state->previousError = error;
        state->previousFilteredPressure = filteredPressure;
        state->previousFilteredPressureRate = filteredPressureRate;
        state->previousOutput = outputFlow;
        state->previousTimestamp = input->timestamp;
        state->activeStrategy = config.strategy;
        return;
    }

    /* ---------- 非自适应策略（P/PI/PID）：逻辑不变 ---------- */

    proportionalTerm = config.kp * error;

    if (config.kpHigh > 0.0 && fabs(input->targetPressure) > 0.0) {
        HYD_REAL errorRatio = fabs(error) / input->targetPressure;
        HYD_REAL fraction = HYD_ClampReal(errorRatio / config.gainBand, 0.0, 1.0);
        HYD_REAL kpEff = config.kp + fraction * (config.kpHigh - config.kp);
        proportionalTerm = kpEff * error;
    }

    derivativeTerm = 0.0;
    if (config.strategySpec->supportsDerivative && config.dt > 0.0) {
        derivativeTerm = -config.kd * filteredPressureRate;
    }

    trackingTerm = 0.0;
    integralTerm = state->integralOutput;

    if (modelActive && input->rippleComp != NULL) {
        HYD_PressureRippleCompInput rippleInput;

        memset(&rippleInput, 0, sizeof(rippleInput));
        rippleInput.order = input->pumpRippleOrder;
        rippleInput.pumpFeedback = input->pumpFeedback;
        rippleInput.referenceMoving = (input->targetPressureRate != 0.0);
        rippleInput.error = error;
        rippleInput.kqFlow = input->kqBarPerSecRpm * input->flowToPumpSpeedGain;
        rippleInput.leakResistanceFlow = (input->systemGainBarPerRpm > 0.0)
            ? input->systemGainBarPerRpm * input->flowToPumpSpeedGain : 0.0;
        rippleInput.kp = config.kp;
        rippleInput.ki = config.ki;
        rippleInput.dt = config.dt;
        HYD_PressureRippleComp_Execute(input->rippleComp, &rippleInput, &rippleOutput);
        rippleFlow = rippleOutput.flow;
    }

    if (trackingRequested) {
        output->trackingApplied = true;
        /* The tracked flow already contains this scan's ripple compensation. */
        if (config.strategySpec->supportsIntegral) {
            integralTerm = HYD_ResolveTrackedIntegralOutput(segment, input,
                                                            feedforwardFlow + rippleFlow,
                                                            proportionalTerm,
                                                            derivativeTerm,
                                                            trackedOutputFlow,
                                                            wasUninitialized);
        } else {
            trackingTerm = trackedOutputFlow - (feedforwardFlow + rippleFlow)
                         - proportionalTerm - derivativeTerm;
        }
    }

    if (state->flowStep.active) {
        if (!trackingRequested && config.integralLimit > 0.0f) {
            integralTerm = HYD_ClampReal(integralTerm, -config.integralLimit, config.integralLimit);
        }
        state->flowStep.lastIntegral = integralTerm;
        if (trackingRequested || !modelActive) {
            HYD_CancelFlowStepTracking(&state->flowStep);
        } else if (state->flowStep.trackLeft) {
            HYD_REAL base = feedforwardFlow + proportionalTerm + integralTerm + derivativeTerm + rippleFlow;
            trackingTerm = HYD_FlowStepTracking(state, filteredPressure, base, config.outputMax,
                                                 input->flowToPumpSpeedGain);
            if (trackingTerm > 0.0f) output->positiveTrackCandidate = trackingTerm;
        }
    }

    if (config.strategySpec->supportsIntegral && config.dt > 0.0 && config.ki > 0.0) {
        integralCandidate = integralTerm + config.ki * error * config.dt;
        if (config.integralLimit > 0.0) {
            integralCandidate = HYD_ClampReal(integralCandidate, -config.integralLimit, config.integralLimit);
        }

        unsaturatedOutput = feedforwardFlow + proportionalTerm
                          + integralCandidate + derivativeTerm + trackingTerm + rippleFlow;

        if ((unsaturatedOutput >= config.outputMin && unsaturatedOutput <= config.outputMax) ||
            (unsaturatedOutput > config.outputMax && error < 0.0) ||
            (unsaturatedOutput < config.outputMin && error > 0.0)) {
            integralTerm = integralCandidate;
        }
    }

    unsaturatedOutput = feedforwardFlow + proportionalTerm
                      + integralTerm + derivativeTerm + trackingTerm + rippleFlow;
    outputFlow = HYD_ClampReal(unsaturatedOutput, config.outputMin, config.outputMax);

    if (output->positiveTrackCandidate > 0.0f) {
        /* A positive candidate is only possible outside relief (outputMin = 0).
         * Keep any unwinding, and omit positive integration on a veto. */
        HYD_REAL old = state->flowStep.lastIntegral;
        HYD_REAL base = feedforwardFlow + proportionalTerm + (integralTerm < old ? integralTerm : old)
                      + derivativeTerm + rippleFlow;
        output->untrackedFlow = HYD_ClampReal(base, config.outputMin, config.outputMax);
    }

    /* Keep reverse flow semantics identical to the RBF path. */
    if (outputFlow < 0.0 &&
        (!state->reliefActive || HYD_ShouldClampReverseFlow(input))) {
        outputFlow = 0.0;
    }

    output->proportionalTerm = proportionalTerm;
    output->integralTerm = integralTerm;
    output->derivativeTerm = derivativeTerm;
    output->trackingTerm = trackingTerm;
    output->feedbackFlow = proportionalTerm + integralTerm + derivativeTerm + trackingTerm;
    output->unsaturatedOutputFlow = unsaturatedOutput;
    output->outputFlow = outputFlow;
    output->saturated = (outputFlow != unsaturatedOutput);

    if (modelActive) {
        if (input->rippleComp != NULL) {
            /* Freeze ripple learning next scan while the output is limited. */
            input->rippleComp->lastClipped = output->saturated;
        }
        output->referencePressureRate = input->targetPressureRate;
        output->rippleCompFlow = rippleFlow;
        HYD_WriteModelDebug(input, feedforwardFlow, output->feedbackFlow, rippleFlow,
                            &rippleOutput, error, HYD_FALSE, motionFlow);
    }

    state->initialized = true;
    state->trackingRequested = false;
    state->integralOutput = integralTerm;
    state->previousError = error;
    state->previousFilteredPressure = filteredPressure;
    state->previousFilteredPressureRate = filteredPressureRate;
    state->previousOutput = outputFlow;
    state->previousTimestamp = input->timestamp;
    state->activeStrategy = config.strategy;
}
