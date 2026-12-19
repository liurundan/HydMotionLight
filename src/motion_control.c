#include "motion_control.h"
#include "toggle_mechanism_pool.h"
#include "diagnostics.h"
#include "motion_planner.h"
#include "motion_time.h"
#include "pressure_controller.h"
#include "safety_state_manager.h"
#include "pump_converter.h"
#include "ramp_controller.h"
#include "recipe_validator.h"
#include "segment_completion.h"
#include "state_reporter.h"
#include "velocity_controller.h"
#include "motion_utils.h"
#include "motion_validator.h"
#include "output_limiter.h"
#include "segment_limits.h"
#include "vp_transfer.h"
#include "hyd_config.h"
#include <math.h>
#include <string.h>

static HYD_PumpFeedback g_sharedPumpFeedback;

void HYD_MotionControl_SetPumpFeedback(const HYD_PumpFeedback* feedback)
{
    if (feedback == NULL) return;
    g_sharedPumpFeedback = *feedback;
}

void HYD_MotionControl_GetPumpFeedback(HYD_PumpFeedback* feedback)
{
    if (feedback == NULL) return;
    *feedback = g_sharedPumpFeedback;
}



/* Internal function declarations */
static HYD_BOOL HYD_QueuePendingCommand(HYD_MotionControlFB* fb,
                                        HYD_FbCommand command,
                                        HYD_UINT segmentIndex,
                                        HYD_TIME timestamp);
static HYD_BOOL HYD_IsValidPressureControllerParameter(HYD_REAL value);
static HYD_BOOL HYD_IsActiveRbfPidSegment(const HYD_MotionControlFB* fb);
static HYD_BOOL HYD_ApplyActiveRbfDebugGain(HYD_MotionControlFB* fb,
                                            HYD_ParameterNumber parameter,
                                            HYD_REAL value);
static void HYD_MotionControlFB_RunRunningState(HYD_MotionControlFB* fb);
static HYD_BOOL HYD_RunRunningStateCompletion(HYD_MotionControlFB* fb,
                                              const HYD_MotionSegment* segment,
                                              const HYD_MotionPlannerOutput* plannerOutput,
                                              const HYD_ExecutionReference* executionReference);
static HYD_DirectCommandKind HYD_InferDirectCommandKindFromSegment(const HYD_MotionSegment* segment);
static void HYD_ClearContinuousAbsoluteContext(HYD_ContinuousAbsoluteContext* ctx);
static void HYD_CopyContinuousAbsoluteContext(HYD_ContinuousAbsoluteContext* dst,
                                              const HYD_ContinuousAbsoluteContext* src);
static HYD_REAL HYD_ResolveFlowPercentBase(const HYD_MotionControlFB* fb);
static void HYD_LatchStopRamp(HYD_MotionControlFB* fb,
                              HYD_BOOL contextValid,
                              HYD_REAL contextCrossingVelocity);
static HYD_BOOL HYD_PrimeSegmentControllers(HYD_MotionControlFB* fb,
                                            const HYD_MotionSegment* segment,
                                            HYD_TIME timestamp,
                                            HYD_BOOL allowFlowCarryover);
static HYD_BOOL HYD_ExecuteActiveSegmentControl(HYD_MotionControlFB* fb,
                                                const HYD_MotionSegment* segment,
                                                HYD_REAL elapsed,
                                                HYD_REAL deltaTime,
                                                HYD_REAL pressureOutputMax,
                                                HYD_REAL flowRisePerScan,
                                                HYD_RampControllerOutput* rampOutput,
                                                HYD_MotionPlannerOutput* plannerOutput,
                                                HYD_PressureControllerOutput* pressureOutput,
                                                HYD_PumpConverterOutput* pumpOutput,
                                                HYD_ExecutionReference* executionReference);
static void HYD_UpdateExecutionDiagnostics(HYD_MotionControlFB* fb,
                                           const HYD_MotionSegment* segment,
                                           const HYD_ExecutionReference* executionReference,
                                           HYD_REAL elapsed);
static void HYD_ConfigureSegmentCriteria(HYD_DiagnosticCriteria* criteria,
                                          HYD_REAL baseThreshold,
                                          HYD_DiagnosticCode code,
                                          HYD_ProtectionAction action);
void HYD_ClearDirectPendingSlot(HYD_MotionControlFB* fb);

/* Diagnostic reporting moved to StateReporter: use
 * HYD_StateReporter_ReportDiagnostic / HYD_StateReporter_ReportFault
 * directly from motion_control to centralize behavior.
 */

typedef HYD_UINT16 HYD_FbStateMask;

#define HYD_FB_STATE_MASK_BIT(state) ((HYD_FbStateMask)(1U << (state)))
#define HYD_DEFAULT_SIM_CYCLE_TIME 0.001f

static HYD_BOOL HYD_UseSimulationFixedStep(const HYD_MotionControlFB* fb) {
    return (fb != NULL) && (fb->_useSimulation || fb->_useFixedCycleTime);
}

static HYD_TIME HYD_GetSimulationCycleTime(const HYD_MotionControlFB* fb) {
    if (fb != NULL && fb->_simulationCycleTime > 0.0f) {
        return fb->_simulationCycleTime;
    }

    return (HYD_TIME)HYD_DEFAULT_SIM_CYCLE_TIME;
}

static HYD_TIME HYD_ConvertSimulationTicksToTime(const HYD_MotionControlFB* fb,
                                                 uint64_t tickCount) {
    return (HYD_TIME)((double)tickCount * (double)HYD_GetSimulationCycleTime(fb));
}

static HYD_TIME HYD_GetSimulationTickElapsed(const HYD_MotionControlFB* fb,
                                             uint64_t startTick) {
    if (fb == NULL || fb->_simTick <= startTick) {
        return 0.0f;
    }

    return HYD_ConvertSimulationTicksToTime(fb, fb->_simTick - startTick);
}

static HYD_MotionDirection HYD_ResolveVelocityGainDirection(const HYD_MotionControlFB* fb,
                                                            const HYD_MotionSegment* segment) {
    if (segment == NULL) {
        return HYD_DIRECTION_HOLD;
    }

    if (fb == NULL) {
        return segment->direction;
    }

    return HYD_Segment_ResolveDirection(segment, &fb->AXIS_REF, fb->_lastActiveDirection);
}

static HYD_REAL HYD_ResolveVelocityToFlowGain(const HYD_MotionControlFB* fb,
                                              const HYD_MotionSegment* segment) {
    HYD_REAL derivedGain;
    HYD_MotionDirection direction;

    if (segment == NULL) {
        return 0.0f;
    }

    direction = HYD_ResolveVelocityGainDirection(fb, segment);
    derivedGain = HYD_CylinderConfig_GetVelocityToFlowGain(
        (fb != NULL) ? &fb->cylinderConfig : NULL,
        direction);
    if (derivedGain > 0.0f) {
        return derivedGain;
    }

    return segment->velocityToFlowGain;
}

static void HYD_ApplyVelocityToFlowGainResolution(const HYD_MotionControlFB* fb,
                                                  HYD_MotionSegment* segment) {
    if (segment == NULL) {
        return;
    }

    segment->velocityToFlowGain = HYD_ResolveVelocityToFlowGain(fb, segment);
}

static HYD_DiagnosticCode HYD_ToggleErrorToRuntimeDiagnostic(
    HYD_ToggleError error) {
    return (error == HYD_TOGGLE_ERROR_POSITION_OUT_OF_RANGE)
        ? HYD_DIAG_CODE_KINEMATICS_POSITION_OUT_OF_RANGE
        : HYD_DIAG_CODE_KINEMATICS_RUNTIME_INVALID;
}

void HYD_MotionControlFB_GetEffectivePumpConfig(const HYD_MotionControlFB *fb,
                                               HYD_REAL *gain,
                                               HYD_REAL *speedLimit)
{
    HYD_REAL effectiveGain = 0.0f;
    HYD_REAL effectiveSpeedLimit = 0.0f;

    if (fb != NULL) {
        if (HYD_PumpConfig_IsValid(&fb->pumpConfig)) {
            effectiveGain = HYD_PumpConfig_GetFlowToSpeedGain(&fb->pumpConfig);
            effectiveSpeedLimit = HYD_PumpConfig_GetSpeedLimit(&fb->pumpConfig);
        } else {
            effectiveGain = fb->FLOW_TO_PUMP_SPEED_GAIN;
            effectiveSpeedLimit = fb->PUMP_SPEED_LIMIT;
        }
    }
    if (gain != NULL) {
        *gain = effectiveGain;
    }
    if (speedLimit != NULL) {
        *speedLimit = effectiveSpeedLimit;
    }
}

static HYD_REAL HYD_GetPumpFlowLimit(const HYD_MotionControlFB *fb)
{
    HYD_REAL gain;
    HYD_REAL speedLimit;
    HYD_REAL flow;

    HYD_MotionControlFB_GetEffectivePumpConfig(fb, &gain, &speedLimit);
    if (!HYD_PumpConverter_ValidateConfig(gain, speedLimit, NULL)) {
        return 0.0f;
    }
    flow = speedLimit / gain;
    return isfinite(flow) ? flow : 0.0f;
}

HYD_REAL HYD_MotionControlFB_GetPressureModeMaxFlow(const HYD_MotionControlFB *fb)
{
    const double percent = HYD_PRESSURE_MODE_MAX_FLOW_PERCENT;
    HYD_REAL modeMaxFlow;

    if (fb == NULL || !isfinite(percent) || percent <= 0.0f || percent > 100.0f) {
        return 0.0f;
    }
    modeMaxFlow = HYD_GetPumpFlowLimit(fb) * (HYD_REAL)(percent / 100.0);
    return isfinite(modeMaxFlow) && modeMaxFlow > 0.0f ? modeMaxFlow : 0.0f;
}

static HYD_REAL HYD_ResolvePressureOutputMax(const HYD_MotionControlFB* fb,
                                              const HYD_MotionSegment* segment) {
    return HYD_MotionUtils_MinReal(segment->maxFlow,
                                  HYD_MotionControlFB_GetPressureModeMaxFlow(fb));
}

static void HYD_ReportKinematicsRuntimeFault(
    HYD_MotionControlFB *fb,
    HYD_DiagnosticCode code,
    const HYD_MotionSegment *segment,
    const HYD_ExecutionReference *references) {
    if (fb == NULL) {
        return;
    }

    fb->STATE.actuatorDirection = HYD_DIRECTION_HOLD;
#if HYD_ENABLE_MECHANISM_TELEMETRY
    fb->STATE.actuatorVelocityCommand = 0.0f;
#endif
    fb->_lastCommandedFlow = 0.0f;
    fb->_plannerState.lastTargetFlow = 0.0f;
    HYD_StateReporter_ApplySafeOutputs(fb);
    HYD_StateReporter_ReportFault(fb, code, fb->AXIS_REF.timestamp,
                                  segment, references);
}

static HYD_BOOL HYD_MotionControlFB_MapActuatorFlowToTemplateVelocity(
    HYD_MotionControlFB *fb,
    const HYD_MotionSegment *segment,
    HYD_REAL actuatorFlow,
    HYD_REAL *templateVelocity,
    HYD_DiagnosticCode *code) {
    HYD_ActuationMapperInput input;
    HYD_ToggleError error = HYD_TOGGLE_ERROR_NONE;
    HYD_MotionDirection direction;
    HYD_REAL signedFlow;

    if (code != NULL) {
        *code = HYD_DIAG_CODE_NONE;
    }
    if (fb == NULL || segment == NULL || templateVelocity == NULL) {
        if (code != NULL) {
            *code = HYD_DIAG_CODE_KINEMATICS_RUNTIME_INVALID;
        }
        return false;
    }

    memset(&input, 0, sizeof(input));
    input.mechanismType = (HYD_MechanismType)fb->mechanismType;
    input.templatePosition = fb->AXIS_REF.position;
    input.cylinderConfig = &fb->cylinderConfig;
    input.fallbackCylinderVelocityToFlowGain =
        segment->velocityToFlowGain;
    if (input.mechanismType == HYD_MECHANISM_FIVE_POINT_TOGGLE) {
        if (fb->mechanismSlot == HYD_TOGGLE_SLOT_NONE) {
            if (code != NULL) {
                *code = HYD_DIAG_CODE_KINEMATICS_RUNTIME_INVALID;
            }
            return false;
        }
        input.toggleConfig =
            HYD_ToggleMechanismPool_GetPrepared(fb->mechanismSlot);
    }

    direction = HYD_ResolveVelocityGainDirection(fb, segment);
    signedFlow = (direction == HYD_DIRECTION_RETRACT)
        ? -HYD_MotionUtils_AbsReal(actuatorFlow)
        : HYD_MotionUtils_AbsReal(actuatorFlow);
    if (!HYD_ActuationMapper_FlowToTemplateVelocity(
            &input, signedFlow, templateVelocity, &error)) {
        if (code != NULL) {
            *code = HYD_ToggleErrorToRuntimeDiagnostic(error);
        }
        return false;
    }
    return true;
}

HYD_BOOL HYD_MotionControlFB_MapTemplateVelocity(
    HYD_MotionControlFB *fb,
    const HYD_MotionSegment *segment,
    HYD_REAL templateVelocity,
    HYD_REAL maxFlow,
    HYD_ActuationMapperOutput *mapped,
    HYD_DiagnosticCode *code) {
    HYD_ActuationMapperInput input;
    HYD_ToggleError error = HYD_TOGGLE_ERROR_NONE;

    if (code != NULL) {
        *code = HYD_DIAG_CODE_NONE;
    }
    if (fb == NULL || segment == NULL || mapped == NULL) {
        if (code != NULL) {
            *code = HYD_DIAG_CODE_KINEMATICS_RUNTIME_INVALID;
        }
        return false;
    }

    memset(&input, 0, sizeof(input));
    input.mechanismType = (HYD_MechanismType)fb->mechanismType;
    input.templatePosition = fb->AXIS_REF.position;
    input.templateVelocity = templateVelocity;
    input.cylinderConfig = &fb->cylinderConfig;
    input.fallbackCylinderVelocityToFlowGain =
        segment->velocityToFlowGain;
    input.maxFlow = maxFlow;

    if (input.mechanismType == HYD_MECHANISM_FIVE_POINT_TOGGLE) {
        if (fb->mechanismSlot == HYD_TOGGLE_SLOT_NONE) {
            if (code != NULL) {
                *code = HYD_DIAG_CODE_KINEMATICS_RUNTIME_INVALID;
            }
            return false;
        }
        input.toggleConfig =
            HYD_ToggleMechanismPool_GetPrepared(fb->mechanismSlot);
    }

    if (!HYD_ActuationMapper_MapVelocity(&input, mapped, &error)) {
        if (code != NULL) {
            *code = HYD_ToggleErrorToRuntimeDiagnostic(error);
        }
        return false;
    }

    fb->STATE.mechanismType = fb->mechanismType;
    fb->STATE.actuatorDirection = mapped->actuatorDirection;
    fb->STATE.mechanismConfigVersion =
        (fb->mechanismType == (HYD_UINT8)HYD_MECHANISM_FIVE_POINT_TOGGLE)
            ? HYD_ToggleMechanismPool_GetVersion(fb->mechanismSlot)
            : 0u;
#if HYD_ENABLE_MECHANISM_TELEMETRY
    fb->STATE.actuatorPosition = mapped->actuatorPosition;
    fb->STATE.actuatorVelocityCommand = mapped->actuatorVelocity;
    fb->STATE.velocityRatio = mapped->velocityRatio;
#endif
    return true;
}

HYD_BOOL HYD_MotionControlFB_ResolveMaxTemplateVelocity(
    const HYD_MotionControlFB *fb,
    HYD_REAL xFrom,
    HYD_REAL xTo,
    HYD_MotionDirection direction,
    HYD_REAL *maxTemplateVelocity,
    HYD_REAL *velocityRatioMax,
    HYD_REAL *flowLimit,
    HYD_DiagnosticCode *code) {
    HYD_ActuationMapperInput input;
    HYD_ToggleError error = HYD_TOGGLE_ERROR_NONE;
    HYD_REAL pumpFlowLimit;
    HYD_REAL limit;

    if (code != NULL) {
        *code = HYD_DIAG_CODE_NONE;
    }
    if (fb == NULL || maxTemplateVelocity == NULL ||
        velocityRatioMax == NULL || flowLimit == NULL) {
        if (code != NULL) {
            *code = HYD_DIAG_CODE_KINEMATICS_RUNTIME_INVALID;
        }
        return false;
    }

    limit = fb->_params.maxFlow;
    pumpFlowLimit = HYD_GetPumpFlowLimit(fb);
    if (pumpFlowLimit > 0.0f && (limit <= 0.0f || pumpFlowLimit < limit)) {
        limit = pumpFlowLimit;
    }

    memset(&input, 0, sizeof(input));
    input.mechanismType = (HYD_MechanismType)fb->mechanismType;
    input.cylinderConfig = &fb->cylinderConfig;
    input.fallbackCylinderVelocityToFlowGain = fb->_params.velocityToFlowGain;
    input.maxFlow = limit;
    if (input.mechanismType == HYD_MECHANISM_FIVE_POINT_TOGGLE) {
        if (fb->mechanismSlot == HYD_TOGGLE_SLOT_NONE) {
            if (code != NULL) {
                *code = HYD_DIAG_CODE_KINEMATICS_RUNTIME_INVALID;
            }
            return false;
        }
        input.toggleConfig =
            HYD_ToggleMechanismPool_GetPrepared(fb->mechanismSlot);
    }

    if (!HYD_ActuationMapper_MaxTemplateVelocityOverRange(
            &input, xFrom, xTo, direction,
            maxTemplateVelocity, velocityRatioMax, &error)) {
        if (code != NULL) {
            *code = HYD_ToggleErrorToRuntimeDiagnostic(error);
        }
        return false;
    }
    *flowLimit = limit;
    return true;
}

static void HYD_RecalculateVelocityFlowLimit(HYD_MotionSegment* segment) {
    (void)segment;
    /* maxFlow is a configured pump/process capability, never a template
     * velocity conversion. Toggle kinematics resolve the dynamic request. */
}

static HYD_TIME HYD_GetSegmentElapsedTime(const HYD_MotionControlFB* fb) {
    if (HYD_UseSimulationFixedStep(fb)) {
        return HYD_GetSimulationTickElapsed(fb, fb->_simSegmentStartTick);
    }

    if (fb == NULL) {
        return 0.0f;
    }

    return fb->AXIS_REF.timestamp - fb->_segmentStartTime;
}

static HYD_TIME HYD_GetRunningDeltaTime(const HYD_MotionControlFB* fb) {
    if (fb == NULL) {
        return 0.0f;
    }

    if (HYD_UseSimulationFixedStep(fb)) {
        return (fb->_simTick > fb->_simLastFeedbackTick)
            ? HYD_ConvertSimulationTicksToTime(fb, fb->_simTick - fb->_simLastFeedbackTick)
            : 0.0f;
    }

    return (fb->_lastFeedbackTimestamp >= 0.0)
        ? (fb->AXIS_REF.timestamp - fb->_lastFeedbackTimestamp)
        : 0.0f;
}

/* Filtered position rate for the motion flow feed (parameter 45), updated on
 * every running scan; HYD_PrimeSegmentControllers re-anchors the position. */
static void HYD_UpdateMotionRate(HYD_MotionControlFB* fb, HYD_TIME deltaTime) {
    HYD_REAL position = fb->AXIS_REF.position;

    if (deltaTime > 0.0f) {
        HYD_REAL raw = (position - fb->_motionPrevPosition) / deltaTime;
        fb->_motionRate += (deltaTime / (HYD_THRESH_PRESSURE_MOTION_RATE_TAU_S + deltaTime)) *
                           (raw - fb->_motionRate);
    }
    fb->_motionPrevPosition = position;
}

/* Filtered position rate along the drive direction (_lastActiveDirection). */
static HYD_REAL HYD_GetDrivenVelocity(const HYD_MotionControlFB* fb) {
    if (fb->_lastActiveDirection == HYD_DIRECTION_POSITIVE) return fb->_motionRate;
    if (fb->_lastActiveDirection == HYD_DIRECTION_NEGATIVE) return -fb->_motionRate;
    return 0.0f;
}

/* 沿驱动方向（_lastActiveDirection）投影，规则同 HYD_GetDrivenVelocity：
 * 正向取原值，负向取反，其余为 0（spec 2026-12-10 §4.2 vs、§4.5 剩余行程）。 */
static HYD_REAL HYD_ProjectOnDriveDirection(const HYD_MotionControlFB* fb, HYD_REAL value) {
    if (fb->_lastActiveDirection == HYD_DIRECTION_POSITIVE) return value;
    if (fb->_lastActiveDirection == HYD_DIRECTION_NEGATIVE) return -value;
    return 0.0f;
}

static HYD_TIME HYD_GetControlTimestamp(const HYD_MotionControlFB* fb) {
    if (HYD_UseSimulationFixedStep(fb)) {
        return HYD_GetSegmentElapsedTime(fb);
    }

    return (fb != NULL) ? fb->AXIS_REF.timestamp : 0.0f;
}

static HYD_TIME HYD_GetDecelerationElapsedTime(const HYD_MotionControlFB* fb) {
    if (fb == NULL || !fb->_isDecelerating) {
        return 0.0f;
    }

    if (HYD_UseSimulationFixedStep(fb)) {
        return HYD_GetSimulationTickElapsed(fb, fb->_simDecelStartTick);
    }

    return fb->AXIS_REF.timestamp - fb->_decelStartTime;
}

static HYD_TIME HYD_GetStopElapsedTime(const HYD_MotionControlFB* fb) {
    if (fb == NULL || !fb->_isStopping) {
        return 0.0f;
    }

    if (HYD_UseSimulationFixedStep(fb)) {
        return HYD_GetSimulationTickElapsed(fb, fb->_simStopStartTick);
    }

    return fb->AXIS_REF.timestamp - fb->_stopStartTime;
}

static HYD_TIME HYD_GetCurrentSegmentTime(const HYD_MotionControlFB* fb) {
    if (HYD_UseSimulationFixedStep(fb)) {
        return HYD_GetSegmentElapsedTime(fb);
    }

    return (fb != NULL) ? fb->AXIS_REF.timestamp : 0.0f;
}

static const HYD_FbStateMask HYD_COMMAND_ALLOWED_STATE_MASKS[HYD_CMD_ACK + 1U] = {
    [HYD_CMD_NONE] = (HYD_FbStateMask)0U,
    [HYD_CMD_START] = HYD_FB_STATE_MASK_BIT(HYD_FB_STATE_IDLE) |
        HYD_FB_STATE_MASK_BIT(HYD_FB_STATE_READY) |
        HYD_FB_STATE_MASK_BIT(HYD_FB_STATE_SEGMENT_COMPLETE) |
        HYD_FB_STATE_MASK_BIT(HYD_FB_STATE_DONE) |
        HYD_FB_STATE_MASK_BIT(HYD_FB_STATE_ABORTED),
    [HYD_CMD_NEXT] = HYD_FB_STATE_MASK_BIT(HYD_FB_STATE_SEGMENT_COMPLETE),
    [HYD_CMD_STOP] = HYD_FB_STATE_MASK_BIT(HYD_FB_STATE_STARTING) |
        HYD_FB_STATE_MASK_BIT(HYD_FB_STATE_RUNNING),
    [HYD_CMD_HOLD] = HYD_FB_STATE_MASK_BIT(HYD_FB_STATE_STARTING) |
        HYD_FB_STATE_MASK_BIT(HYD_FB_STATE_RUNNING),
    [HYD_CMD_RESUME] = HYD_FB_STATE_MASK_BIT(HYD_FB_STATE_HOLD),
    [HYD_CMD_ABORT] = HYD_FB_STATE_MASK_BIT(HYD_FB_STATE_IDLE) |
        HYD_FB_STATE_MASK_BIT(HYD_FB_STATE_READY) |
        HYD_FB_STATE_MASK_BIT(HYD_FB_STATE_STARTING) |
        HYD_FB_STATE_MASK_BIT(HYD_FB_STATE_RUNNING) |
        HYD_FB_STATE_MASK_BIT(HYD_FB_STATE_SEGMENT_COMPLETE) |
        HYD_FB_STATE_MASK_BIT(HYD_FB_STATE_DONE) |
        HYD_FB_STATE_MASK_BIT(HYD_FB_STATE_ABORTED) |
        HYD_FB_STATE_MASK_BIT(HYD_FB_STATE_HOLD) |
        HYD_FB_STATE_MASK_BIT(HYD_FB_STATE_FAULT),
    [HYD_CMD_RESET] = (HYD_FbStateMask)0U,
    [HYD_CMD_ACK] = HYD_FB_STATE_MASK_BIT(HYD_FB_STATE_DISABLED) |
        HYD_FB_STATE_MASK_BIT(HYD_FB_STATE_IDLE) |
        HYD_FB_STATE_MASK_BIT(HYD_FB_STATE_READY) |
        HYD_FB_STATE_MASK_BIT(HYD_FB_STATE_SEGMENT_COMPLETE) |
        HYD_FB_STATE_MASK_BIT(HYD_FB_STATE_HOLD) |
        HYD_FB_STATE_MASK_BIT(HYD_FB_STATE_DONE) |
        HYD_FB_STATE_MASK_BIT(HYD_FB_STATE_ABORTED)
};

/* String conversion functions moved to motion_utils module
 * Use HYD_MotionUtils_CommandToString and HYD_MotionUtils_StateToString
 */

/* Helper functions moved to motion_validator module
 * Use HYD_MotionValidator_ResolveEffectiveFbState,
 * HYD_MotionValidator_UsesRecipeSource, and
 * HYD_MotionValidator_HasSelectedStartSource
 */

static void HYD_ResetReadyContextPreview(HYD_MotionControlFB* fb) {
    if (fb == NULL) {
        return;
    }

    if (HYD_MotionValidator_UsesRecipeSource(fb) && fb->RECIPE_SIZE > 0U) {
        fb->STATE.currentSegmentIndex = 0U;
    } else {
        fb->STATE.currentSegmentIndex = HYD_MAX_SEGMENTS;
    }
}

static const HYD_MotionSegment* HYD_ResolveStartSourceSegment(const HYD_MotionControlFB* fb,
                                                              size_t requestedSegmentIndex,
                                                              size_t* resolvedSegmentIndex,
                                                              HYD_SegmentSource* resolvedSource) {
    return HYD_MotionValidator_ResolveStartSourceSegment(fb, requestedSegmentIndex,
                                                          resolvedSegmentIndex, resolvedSource);
}

static HYD_BOOL HYD_IsCommandAllowedInState(HYD_FbCommand command, HYD_FbState state) {
    HYD_FbStateMask mask;

    if ((HYD_UINT)state >= (sizeof(HYD_FbStateMask) * 8U)) {
        return false;
    }

    if ((HYD_UINT)command >= (sizeof(HYD_COMMAND_ALLOWED_STATE_MASKS) / sizeof(HYD_COMMAND_ALLOWED_STATE_MASKS[0]))) {
        return false;
    }

    mask = HYD_COMMAND_ALLOWED_STATE_MASKS[(HYD_UINT)command];
    return (mask & HYD_FB_STATE_MASK_BIT(state)) != 0U;
}

static const HYD_MotionSegment* HYD_ResolveCommandDiagnosticSegment(const HYD_MotionControlFB* fb,
                                                                    HYD_FbCommand command,
                                                                    HYD_UINT requestedSegmentIndex) {
    if (fb == NULL) {
        return NULL;
    }

    if (command == HYD_CMD_START) {
        return HYD_ResolveStartSourceSegment(fb, requestedSegmentIndex, NULL, NULL);
    }

    if (fb->_activeSegmentValid) {
        return &fb->_activeSegment;
    }

    if (fb->STATE.currentSegmentIndex < fb->RECIPE_SIZE) {
        return &fb->RECIPE[fb->STATE.currentSegmentIndex];
    }

    return NULL;
}

static void HYD_ReportCommandNotAllowed(HYD_MotionControlFB* fb,
                                        HYD_FbCommand command,
                                        HYD_FbState state,
                                        HYD_TIME eventTimestamp,
                                        HYD_UINT requestedSegmentIndex,
                                        const HYD_ExecutionReference* references) {
    if (fb == NULL) {
        return;
    }

    HYD_StateReporter_ReportDiagnostic(fb,
                                       HYD_DIAG_CODE_COMMAND_NOT_ALLOWED,
                                       HYD_DIAG_SEVERITY_WARNING,
                                       eventTimestamp,
                                       HYD_ResolveCommandDiagnosticSegment(fb, command, requestedSegmentIndex),
                                       references);
}

static HYD_BOOL HYD_RequestCommandQueue(HYD_MotionControlFB* fb,
                                        HYD_FbCommand command,
                                        HYD_UINT segmentIndex,
                                        HYD_TIME timestamp,
                                        const HYD_ExecutionReference* references) {
    HYD_FbState effectiveState;

    if (fb == NULL) {
        return false;
    }

    effectiveState = HYD_MotionValidator_ResolveEffectiveFbState(fb);
    if (!HYD_IsCommandAllowedInState(command, effectiveState)) {
        if (effectiveState != HYD_FB_STATE_FAULT) {
            HYD_ReportCommandNotAllowed(fb,
                                        command,
                                        effectiveState,
                                        timestamp,
                                        segmentIndex,
                                        references);
        }
        return false;
    }

    if (command != HYD_CMD_ABORT && fb->_pendingCommand != HYD_CMD_NONE) {
        HYD_StateReporter_ReportDiagnostic(fb,
                                           HYD_DIAG_CODE_COMMAND_NOT_ALLOWED,
                                           HYD_DIAG_SEVERITY_WARNING,
                                           timestamp,
                                           HYD_ResolveCommandDiagnosticSegment(fb, command, segmentIndex),
                                           references);
        return false;
    }

    return HYD_QueuePendingCommand(fb, command, segmentIndex, timestamp);
}

/* Removed HYD_AxisRefIsValid - now using HYD_MotionUtils_AxisRefIsValid directly */

static void HYD_ClearStartCommandInput(HYD_MotionControlFB* fb) {
    if (fb == NULL) {
        return;
    }

    fb->START_SEGMENT = false;
    fb->START_SEGMENT_INDEX = 0U;
}

static void HYD_ClearPendingCommand(HYD_MotionControlFB* fb) {
    if (fb == NULL) {
        return;
    }

    fb->_pendingCommand = HYD_CMD_NONE;
    fb->_pendingCommandSegmentIndex = 0U;
    fb->_pendingCommandTimestamp = 0.0;
}

static void HYD_ClearContinuousAbsoluteContext(HYD_ContinuousAbsoluteContext* ctx) {
    if (ctx == NULL) {
        return;
    }

    memset(ctx, 0, sizeof(*ctx));
    ctx->phase = HYD_CONTABS_PHASE_NONE;
}

static void HYD_CopyContinuousAbsoluteContext(HYD_ContinuousAbsoluteContext* dst,
                                              const HYD_ContinuousAbsoluteContext* src) {
    if (dst == NULL) {
        return;
    }

    if (src == NULL || !src->valid) {
        HYD_ClearContinuousAbsoluteContext(dst);
        return;
    }

    *dst = *src;
}

typedef struct {
    HYD_BOOL valid;
    HYD_MotionPlannerState plannerState;
    HYD_REAL pumpSpeed;
    HYD_REAL lastCommandedFlow;
    HYD_REAL plannedVelocity;
    HYD_REAL plannedFlow;
    HYD_REAL commandedPumpSpeed;
    HYD_MotionDirection plannedDirection;
    HYD_REAL simTargetVelocity;
    HYD_REAL simTargetFlow;
    HYD_REAL simTargetPressure;
} HYD_DirectContinuityState;

static HYD_REAL HYD_ResolveContinuitySignedVelocity(
    const HYD_MotionControlFB* fb,
    HYD_BOOL allowFeedbackFallback) {
    if (fb == NULL) {
        return 0.0f;
    }

    if (fabs(fb->_plannerState.lastTargetVelocity) > 0.0f) {
        return fb->_plannerState.lastTargetVelocity;
    }
    if (!allowFeedbackFallback && fb->_plannerState.initialized) {
        return fb->_plannerState.lastTargetVelocity;
    }
    if (fabs(fb->STATE.plannedVelocity) > 0.0f) {
        return fb->STATE.plannedVelocity;
    }
    if (fabs(fb->_simFeedback.targetVelocity) > 0.0f) {
        return fb->_simFeedback.targetVelocity;
    }

    return allowFeedbackFallback ? fb->AXIS_REF.velocity : 0.0f;
}

static HYD_REAL HYD_ResolveContinuityFlowMagnitude(const HYD_MotionControlFB* fb) {
    if (fb == NULL) {
        return 0.0f;
    }

    if (fabs(fb->_plannerState.lastTargetFlow) > 0.0f) {
        return HYD_MotionUtils_AbsReal(fb->_plannerState.lastTargetFlow);
    }
    if (fb->STATE.plannedFlow > 0.0f) {
        return fb->STATE.plannedFlow;
    }
    if (fabs(fb->_simFeedback.targetFlow) > 0.0f) {
        return HYD_MotionUtils_AbsReal(fb->_simFeedback.targetFlow);
    }

    return HYD_MotionUtils_AbsReal(fb->AXIS_REF.flow);
}

static HYD_REAL HYD_ResolveContinuityPumpSpeed(const HYD_MotionControlFB* fb,
                                               HYD_REAL flowMagnitude) {
    HYD_REAL effectiveGain;
    HYD_REAL effectiveLimit;

    if (fb == NULL) {
        return 0.0f;
    }

    if (fb->PUMP_SPEED > 0.0f) {
        return fb->PUMP_SPEED;
    }

    if (flowMagnitude <= 0.0f) {
        return 0.0f;
    }

    HYD_MotionControlFB_GetEffectivePumpConfig(fb, &effectiveGain, &effectiveLimit);

    return HYD_ClampReal(flowMagnitude * effectiveGain, 0.0f, effectiveLimit);
}

static HYD_BOOL HYD_IsPumpContinuityMode(HYD_ControlMode mode) {
    return mode == HYD_MODE_POSITION ||
           mode == HYD_MODE_SPEED_RAMP ||
           mode == HYD_MODE_PRESSURE_CLOSED_LOOP;
}

static HYD_BOOL HYD_IsPlannerMotionMode(HYD_ControlMode mode) {
    return mode == HYD_MODE_POSITION || mode == HYD_MODE_SPEED_RAMP;
}

static HYD_BOOL HYD_DirectHandoverDirectionsCompatible(
    const HYD_MotionControlFB* fb,
    const HYD_MotionSegment* successor) {
    HYD_MotionDirection previousDirection;
    HYD_MotionDirection successorDirection;

    if (fb == NULL || successor == NULL || !fb->_activeSegmentValid) {
        return false;
    }

    if (fb->_activeSegment.mode == HYD_MODE_PRESSURE_CLOSED_LOOP ||
        successor->mode == HYD_MODE_PRESSURE_CLOSED_LOOP) {
        return true;
    }

    previousDirection = HYD_Segment_ResolveDirection(
        &fb->_activeSegment, &fb->AXIS_REF, fb->_lastActiveDirection);
    successorDirection = HYD_Segment_ResolveDirection(
        successor, &fb->AXIS_REF, fb->_lastActiveDirection);
    return previousDirection == successorDirection;
}

static void HYD_CaptureDirectContinuityState(const HYD_MotionControlFB* fb,
                                             HYD_DirectContinuityState* state,
                                             HYD_BOOL allowFeedbackFallback) {
    HYD_REAL signedVelocity;
    HYD_REAL flowMagnitude;

    if (state == NULL) {
        return;
    }

    memset(state, 0, sizeof(*state));
    if (fb == NULL) {
        return;
    }

    signedVelocity = HYD_ResolveContinuitySignedVelocity(
        fb, allowFeedbackFallback);
    flowMagnitude = HYD_ResolveContinuityFlowMagnitude(fb);

    state->plannerState = fb->_plannerState;
    if (fabs(state->plannerState.lastTargetVelocity) <= 0.0f &&
        fabs(signedVelocity) > 0.0f) {
        state->plannerState.lastTargetVelocity = signedVelocity;
    }
    if (state->plannerState.lastTargetFlow <= 0.0f &&
        flowMagnitude > 0.0f) {
        state->plannerState.lastTargetFlow = flowMagnitude;
    }
    if (fabs(state->plannerState.lastTargetVelocity) > 0.0f ||
        state->plannerState.lastTargetFlow > 0.0f) {
        state->plannerState.initialized = true;
    }

    state->pumpSpeed = HYD_ResolveContinuityPumpSpeed(fb, flowMagnitude);
    state->lastCommandedFlow = fb->_lastCommandedFlow;
    if (fabs(state->lastCommandedFlow) <= 0.0 && flowMagnitude > 0.0) {
        state->lastCommandedFlow = flowMagnitude;
    }
    if (fb->_limiterState.pressureLimitActive) {
        /* 限压 PI 被选中时实际执行流量可以是 0（spec 2026-11-26 §4.2）：保留实际值，
         * 不用规划流量代替，否则接管后跟踪源退回限压前的流量。 */
        state->pumpSpeed = (fb->PUMP_SPEED > 0.0f) ? fb->PUMP_SPEED : 0.0f;
        state->lastCommandedFlow = fb->_lastCommandedFlow;
    }
    state->plannedVelocity = signedVelocity;
    state->plannedFlow = flowMagnitude;
    state->commandedPumpSpeed = fb->STATE.commandedPumpSpeed;
    if (state->commandedPumpSpeed <= 0.0f) {
        state->commandedPumpSpeed = state->pumpSpeed;
    }
    state->plannedDirection = fb->STATE.plannedDirection;
    if (state->plannedDirection == HYD_DIRECTION_HOLD &&
        fabs(signedVelocity) > 0.0f) {
        state->plannedDirection = (signedVelocity >= 0.0f)
            ? HYD_DIRECTION_EXTEND
            : HYD_DIRECTION_RETRACT;
    }
    state->simTargetVelocity = signedVelocity;
    state->simTargetFlow = flowMagnitude;
    state->simTargetPressure = fb->_simFeedback.targetPressure;
    state->valid = true;
}

static void HYD_RestoreDirectContinuityState(HYD_MotionControlFB* fb,
                                             const HYD_DirectContinuityState* state) {
    if (fb == NULL || state == NULL || !state->valid) {
        return;
    }

    fb->_plannerState = state->plannerState;
    fb->PUMP_SPEED = state->pumpSpeed;
    fb->_lastCommandedFlow = state->lastCommandedFlow;
    fb->STATE.plannedVelocity = state->plannedVelocity;
    fb->STATE.plannedFlow = state->plannedFlow;
    fb->STATE.commandedPumpSpeed = state->commandedPumpSpeed;
    fb->STATE.plannedDirection = state->plannedDirection;
    fb->_simFeedback.targetVelocity = state->simTargetVelocity;
    fb->_simFeedback.targetFlow = state->simTargetFlow;
    fb->_simFeedback.targetPressure = state->simTargetPressure;

    if (fb->_activeSegment.mode == HYD_MODE_PRESSURE_CLOSED_LOOP) {
        HYD_REAL maxFlow = HYD_ResolvePressureOutputMax(fb, &fb->_activeSegment);
        HYD_REAL gain;

        HYD_MotionControlFB_GetEffectivePumpConfig(fb, &gain, NULL);
        if (fb->PUMP_SPEED > maxFlow * gain) {
            fb->PUMP_SPEED = maxFlow * gain;
            fb->STATE.commandedPumpSpeed = fb->PUMP_SPEED;
            fb->_lastCommandedFlow = maxFlow;
            fb->STATE.plannedFlow = maxFlow;
            fb->_simFeedback.targetFlow = maxFlow;
            fb->STATE.limitFlags |= HYD_LIMIT_FLAG_FLOW;
        }
    }
}

static HYD_REAL HYD_ResolveSegmentBrakingAccelerationForBlend(const HYD_MotionSegment* segment) {
    if (segment == NULL) {
        return 0.0;
    }
    return (segment->maxDeceleration > 0.0)
        ? segment->maxVelocity / HYD_MotionTimeMsToSeconds(segment->maxDeceleration)
        : segment->maxVelocity / HYD_MotionTimeMsToSeconds(segment->maxAcceleration);
}

static void HYD_ClearDirectBlendContext(HYD_MotionControlFB* fb) {
    if (fb == NULL) {
        return;
    }
    memset(&fb->_directBlendContext, 0, sizeof(fb->_directBlendContext));
    fb->_directBlendContext.bufferMode = HYD_BUFFER_MODE_ABORT;
}

static HYD_BOOL HYD_IsDirectBlendMode(HYD_BufferMode bufferMode) {
    return bufferMode >= HYD_BUFFER_MODE_BLENDING_LOW &&
           bufferMode <= HYD_BUFFER_MODE_BLENDING_HIGH;
}

static HYD_BOOL HYD_IsFinitePositionSegment(const HYD_MotionSegment* segment) {
    return segment != NULL &&
           segment->mode == HYD_MODE_POSITION &&
           segment->endCondition == HYD_END_POSITION &&
           segment->maxVelocity > 0.0 &&
           segment->maxAcceleration > 0.0 &&
           HYD_ResolveSegmentBrakingAccelerationForBlend(segment) > 0.0;
}

static HYD_BOOL HYD_AreBlendDirectionsCompatible(const HYD_MotionControlFB* fb,
                                                 const HYD_MotionSegment* activeSegment,
                                                 const HYD_MotionSegment* pendingSegment) {
    HYD_MotionDirection activeDirection;
    HYD_MotionDirection pendingDirection;

    if (fb == NULL || activeSegment == NULL || pendingSegment == NULL) {
        return false;
    }

    activeDirection = HYD_Segment_ResolveDirection(activeSegment, &fb->AXIS_REF,
                                                    fb->_lastActiveDirection);
    pendingDirection = HYD_Segment_ResolveDirection(pendingSegment, &fb->AXIS_REF,
                                                     fb->_lastActiveDirection);

    return (activeDirection == HYD_DIRECTION_EXTEND ||
            activeDirection == HYD_DIRECTION_RETRACT) &&
           activeDirection == pendingDirection;
}

static HYD_REAL HYD_ResolveDirectCommandLogicalStartPosition(const HYD_MotionControlFB* fb) {
    if (fb == NULL) {
        return 0.0;
    }

    if (fb->_directBlendContext.active) {
        return fb->_directBlendContext.switchPosition;
    }

    if (fb->_activeSegmentValid &&
        fb->_activeSegment.mode == HYD_MODE_POSITION &&
        fb->_activeSegment.endCondition == HYD_END_POSITION) {
        return fb->_activeSegment.targetPosition;
    }

    if (fb->DIRECT_SEGMENT_VALID &&
        fb->DIRECT_SEGMENT.mode == HYD_MODE_POSITION &&
        fb->DIRECT_SEGMENT.endCondition == HYD_END_POSITION) {
        return fb->DIRECT_SEGMENT.targetPosition;
    }

    return fb->AXIS_REF.position;
}

static HYD_BOOL HYD_IsForcedDirectionTargetCompatible(HYD_MotionDirection direction,
                                                      HYD_REAL targetPosition,
                                                      HYD_REAL referencePosition,
                                                      HYD_REAL positionTolerance) {
    if (direction == HYD_DIRECTION_POSITIVE) {
        return targetPosition >= referencePosition - positionTolerance;
    }

    if (direction == HYD_DIRECTION_NEGATIVE) {
        return targetPosition <= referencePosition + positionTolerance;
    }

    return true;
}

static HYD_BOOL HYD_DirectCommandNeedsPositionDirectionCheck(const HYD_MotionSegment* segment) {
    return segment != NULL &&
           segment->mode == HYD_MODE_POSITION &&
           segment->endCondition == HYD_END_POSITION &&
           (segment->direction == HYD_DIRECTION_POSITIVE ||
            segment->direction == HYD_DIRECTION_NEGATIVE);
}

static HYD_BOOL HYD_ReportDirectCommandDiagnostic(HYD_MotionControlFB* fb,
                                                  const HYD_MotionSegment* segment,
                                                  HYD_DiagnosticCode code,
                                                  HYD_TIME timestamp) {
    if (fb == NULL) {
        return false;
    }

    HYD_StateReporter_ReportDiagnostic(fb,
                                       code,
                                       HYD_DIAG_SEVERITY_WARNING,
                                       timestamp,
                                       segment,
                                       &fb->STATE.references);
    return false;
}

static HYD_REAL HYD_SelectDirectBlendVelocity(HYD_BufferMode bufferMode,
                                              const HYD_MotionSegment* activeSegment,
                                              const HYD_MotionSegment* pendingSegment) {
    HYD_REAL previousVelocity;
    HYD_REAL nextVelocity;

    if (activeSegment == NULL || pendingSegment == NULL) {
        return 0.0;
    }

    previousVelocity = activeSegment->maxVelocity;
    nextVelocity = pendingSegment->maxVelocity;

    switch (bufferMode) {
        case HYD_BUFFER_MODE_BLENDING_LOW:
            return HYD_MotionUtils_MinReal(previousVelocity, nextVelocity);
        case HYD_BUFFER_MODE_BLENDING_PREVIOUS:
            return previousVelocity;
        case HYD_BUFFER_MODE_BLENDING_NEXT:
            return nextVelocity;
        case HYD_BUFFER_MODE_BLENDING_HIGH:
            return (previousVelocity > nextVelocity) ? previousVelocity : nextVelocity;
        default:
            return 0.0;
    }
}

static HYD_REAL HYD_ResolveDirectBlendSwitchTolerance(const HYD_MotionSegment* activeSegment,
                                                      HYD_REAL selectedVelocity) {
    HYD_REAL tolerance;
    HYD_REAL terminalVelocity;
    HYD_REAL deceleration;
    HYD_REAL throughVelocityDistance;

    if (activeSegment == NULL) {
        return 0.0f;
    }

    tolerance = HYD_Segment_GetPositionTolerance(activeSegment);
    deceleration = (activeSegment->maxDeceleration > 0.0f)
        ? activeSegment->maxVelocity /
            HYD_MotionTimeMsToSeconds(activeSegment->maxDeceleration)
        : activeSegment->maxVelocity /
            HYD_MotionTimeMsToSeconds(activeSegment->maxAcceleration);
    terminalVelocity = HYD_ClampReal(selectedVelocity,
                                     0.0f,
                                     activeSegment->maxVelocity);
    if (terminalVelocity <= 0.0f || deceleration <= 0.0f) {
        return tolerance;
    }

    /* Direct blending needs a switch window large enough to keep the through
     * velocity. The user position tolerance remains the final completion
     * tolerance; this derived distance is only for the blend handoff. */
    throughVelocityDistance = (terminalVelocity * terminalVelocity) /
                              (2.0f * deceleration);
    return (throughVelocityDistance > tolerance) ? throughVelocityDistance : tolerance;
}

/* 复刻 motion_planner.c HYD_CompareTolerance（static，不可跨文件引用）的
 * 相对容差数值语义；机械容差不是调参阈值，不进 hyd_config.h。 */
static HYD_BOOL HYD_ContinuousAnchorValueMatches(HYD_REAL left, HYD_REAL right) {
    HYD_REAL magnitude = (fabs(left) > fabs(right)) ? fabs(left) : fabs(right);
    HYD_REAL tolerance = magnitude * 16.0 * HYD_REAL_EPSILON;

    if (tolerance < 16.0 * HYD_REAL_EPSILON) {
        tolerance = 16.0 * HYD_REAL_EPSILON;
    }
    return fabs(left - right) <= tolerance;
}

/* approach 方向 → 符号，复刻 motion_planner.c HYD_GetDirectionSign 的映射 */
static HYD_REAL HYD_ResolveApproachDirectionSign(HYD_MotionDirection direction) {
    switch (direction) {
        case HYD_DIRECTION_EXTEND:
            return 1.0;
        case HYD_DIRECTION_RETRACT:
            return -1.0;
        default:
            return 0.0;
    }
}

/* 接管携带的前置段加速锚定有效判据（全部满足）：
 * 1) planner state 已初始化；2) 过渡时间 > 0；
 * 3) 带符号速率沿 approach 方向为正（有意收紧：防止入口超速的减速锚定
 *    在 t_dec==t_acc 时被误读为加速度）；
 * 4) 锚定目标 ≈ 段巡航速度；5) 锚定过渡时间 ≈ 段加速时间。 */
static HYD_BOOL HYD_HasCarriedAccelerationAnchor(const HYD_MotionControlFB* fb,
                                                 const HYD_MotionSegment* segment,
                                                 HYD_REAL approachSign) {
    if (!fb->_plannerState.initialized ||
        fb->_plannerState.transitionTimeMs <= 0.0f ||
        fb->_plannerState.transitionRate * approachSign <= 0.0f) {
        return false;
    }
    if (!HYD_ContinuousAnchorValueMatches(
            fb->_plannerState.transitionTargetVelocity * approachSign,
            segment->maxVelocity)) {
        return false;
    }
    return HYD_ContinuousAnchorValueMatches(
        fb->_plannerState.transitionTimeMs,
        HYD_NormalizeMotionTimeMs(segment->maxAcceleration));
}

/* spec §4.3.7（2026-11-20）保持流量终点：终点流量 ≈ 本段流量、且本段不降流量时，段内不需要
 * 速度域刹车——泵流量不变，曲肘速比自己让动模板降到终点速度。
 * 条件 3：q_end ≥ q_seg·(1 − r)，q_end = |v_end| / v_lim × q_lim，q_seg = min(pct·Q_base, q_lim)；相对容差，
 *   低百分比时不会把 10%/8% 这类明显降速的终点当成保持流量；
 * 条件 4：q_seg ≥ q0 − r·Q_base，q0 为续接恢复后的上一拍指令流量（与流量斜坡锚定同一起点）。
 * 降流量段的流量斜坡可能在目标点前走不完，不满足条件 4，保留速度域刹车兜底。
 * r = HYD_FLOW_PERCENT_RAMP_EQUAL_RATIO；条件 4 与斜坡锚定一样用绝对容差 r·Q_base（|Δq| ≤ r·Q_base 时斜坡
 *   速率取 Q_base / t_acc，约 r·t_acc 内走完，不需要刹车兜底）。 */
static HYD_BOOL HYD_IsContinuousAbsoluteFlowHoldEnd(const HYD_MotionControlFB* fb,
                                                   const HYD_ContinuousAbsoluteContext* ctx,
                                                   const HYD_MotionSegment* segment,
                                                   HYD_REAL requested) {
    HYD_REAL base;
    HYD_REAL velocityLimit = 0.0f;
    HYD_REAL ratio = 0.0f;
    HYD_REAL flowLimit = 0.0f;
    HYD_REAL segmentFlow;
    HYD_REAL endFlow;
    HYD_REAL tolerance;
    HYD_DiagnosticCode code = HYD_DIAG_CODE_NONE;

    if (!(ctx->flowPercent > 0.0f)) {
        return false;
    }
    base = HYD_ResolveFlowPercentBase(fb);
    if (!(base > 0.0f) ||
        !HYD_MotionControlFB_ResolveMaxTemplateVelocity(fb,
                                                        segment->targetPosition,
                                                        segment->targetPosition,
                                                        ctx->approachDirection,
                                                        &velocityLimit,
                                                        &ratio,
                                                        &flowLimit,
                                                        &code) ||
        !(velocityLimit > 0.0f) || !(flowLimit > 0.0f)) {
        return false;
    }
    tolerance = HYD_FLOW_PERCENT_RAMP_EQUAL_RATIO * base;
    segmentFlow = ctx->flowPercent * 0.01f * base;
    if (segmentFlow > flowLimit) {
        segmentFlow = flowLimit;
    }
    endFlow = requested / velocityLimit * flowLimit;
    if (endFlow < segmentFlow * (1.0f - HYD_FLOW_PERCENT_RAMP_EQUAL_RATIO)) {
        return false;
    }
    return segmentFlow >= fabs(fb->_plannerState.lastTargetFlow) - tolerance;
}

static HYD_REAL HYD_ResolveContinuousAbsoluteCrossingVelocity(
    const HYD_MotionControlFB* fb,
    const HYD_ContinuousAbsoluteContext* ctx,
    const HYD_MotionSegment* segment) {
    HYD_REAL remainingDistance;
    HYD_REAL projectedVelocity;
    HYD_REAL requested;

    if (fb == NULL || ctx == NULL || segment == NULL) {
        return 0.0f;
    }

    requested = fabs(ctx->sustainVelocity);

    if (ctx->sustainDirection != ctx->approachDirection) {
        return 0.0f;
    }

    /* A zero terminal velocity is a planned stop.  Its crossing target is
     * exactly zero; do not let a noisy measured velocity participate in the
     * normal end-velocity planning decision.  Actual velocity remains used
     * later for stop completion and INENDVELOCITY qualification. */
    if (requested <= HYD_THRESH_DECEL_TARGET_VEL_DONE) {
        return 0.0f;
    }

    /* spec §4.3.7：保持流量终点不做可达峰值封顶和速度域刹车。只改传给规划器的
     * 终点速度，sustainVelocity 与 InEndVelocity 判定不变；与 adaptEndVelEnabled 无关。 */
    if (HYD_IsContinuousAbsoluteFlowHoldEnd(fb, ctx, segment, requested)) {
        return segment->maxVelocity;
    }

    remainingDistance = fabs(segment->targetPosition - fb->AXIS_REF.position);
    projectedVelocity = fabs(fb->AXIS_REF.velocity);

    if (!ctx->adaptEndVelEnabled) {
        return requested;
    }

    if (projectedVelocity < requested) {
        /* 语义A：规划器从当前速度以 (巡航目标-当前)/t_acc 锚定加速；
         * 若接管携带的前置段加速锚定仍有效，规划器保持缓存速率继续
         * 加速，可达加速度取锚定速率而不是新起一条斜坡。 */
        HYD_REAL acceleration;
        HYD_REAL reachable;

        if (HYD_HasCarriedAccelerationAnchor(
                fb, segment,
                HYD_ResolveApproachDirectionSign(ctx->approachDirection))) {
            acceleration = fabs(fb->_plannerState.transitionRate);
        } else {
            acceleration = (segment->maxVelocity - projectedVelocity) /
                HYD_MotionTimeMsToSeconds(segment->maxAcceleration);
        }

        if (acceleration < 0.0f) {
            acceleration = 0.0f;
        }
        reachable = sqrt(projectedVelocity * projectedVelocity +
                         2.0f * acceleration * remainingDistance);
        return HYD_ClampReal(reachable, 0.0f, requested);
    }

    if (projectedVelocity > requested) {
        /* Adaptation may preserve the requested terminal velocity when it is
         * reachable, but must never raise it to compensate for insufficient
         * braking distance. On a non-reversible hydraulic axis, commanding a
         * higher crossing target would increase overshoot. */
        return requested;
    }

    return requested;
}

/* 泵流量百分比模式的基准流量：泵转速上限对应的流量；未配置泵时取 maxFlow。 */
static HYD_REAL HYD_ResolveFlowPercentBase(const HYD_MotionControlFB* fb) {
    HYD_REAL base = HYD_GetPumpFlowLimit(fb);

    if (!(base > 0.0f)) {
        base = fb->_params.maxFlow;
    }
    return (base > 0.0f) ? base : 0.0f;
}

/* 段启动时锚定流量斜坡（固定耗时语义，2026-11-10）：从上一拍指令流量出发，
 * 上升用 t_acc、下降用 t_dec 到达目标百分比。须在续接恢复规划状态之后调用。
 * 同流量续接（|Δq| ≤ HYD_FLOW_PERCENT_RAMP_EQUAL_RATIO × Q_base）取 Q_base / t_acc。 */
static void HYD_AnchorContinuousAbsoluteFlowRamp(HYD_MotionControlFB* fb,
                                                 HYD_ContinuousAbsoluteContext* ctx,
                                                 const HYD_MotionSegment* segment) {
    HYD_REAL base;
    HYD_REAL target;
    HYD_REAL start;
    HYD_REAL seconds;

    if (fb == NULL || ctx == NULL || segment == NULL) {
        return;
    }
    ctx->flowRampRate = 0.0f;
    if (!(ctx->flowPercent > 0.0f)) {
        return;
    }
    base = HYD_ResolveFlowPercentBase(fb);
    target = ctx->flowPercent * 0.01f * base;
    start = fabs(fb->_plannerState.lastTargetFlow);
    seconds = HYD_MotionTimeMsToSeconds((target < start)
                                            ? segment->maxDeceleration
                                            : segment->maxAcceleration);
    ctx->flowRampRate = (fabs(target - start) > HYD_FLOW_PERCENT_RAMP_EQUAL_RATIO * base)
        ? fabs(target - start) / seconds
        : base / HYD_MotionTimeMsToSeconds(segment->maxAcceleration);
}

static HYD_BOOL HYD_IsContinuousAbsoluteVelocityReached(const HYD_MotionSegment* segment,
                                                        HYD_REAL actualVelocity,
                                                        HYD_REAL targetVelocity) {
    HYD_REAL configuredTolerance = 0.0f;
    HYD_REAL tolerance;

    if (segment != NULL && segment->stableVelocityLimit > 0.0f) {
        configuredTolerance = segment->stableVelocityLimit;
    } else if (segment != NULL && segment->velocityTolerance > 0.0f) {
        configuredTolerance = segment->velocityTolerance;
    }

    if (configuredTolerance > 0.0f) {
        tolerance = configuredTolerance;
    } else if (fabs(targetVelocity) <= HYD_THRESH_DECEL_TARGET_VEL_DONE) {
        /* Zero-end completion uses the same near-zero threshold as normal
         * position completion so INENDVELOCITY cannot finish the process
         * layer before the direct ticket is actually complete. */
        tolerance = HYD_THRESH_STOP_VEL_DONE_MAG;
    } else {
        tolerance = ((fabs(targetVelocity) * 0.05f) > 0.01f)
            ? (fabs(targetVelocity) * 0.05f)
            : 0.01f;
    }

    return fabs(actualVelocity - targetVelocity) <= tolerance;
}

static HYD_MotionSegment HYD_BuildContinuousAbsoluteSustainSegment(
    const HYD_MotionControlFB* fb,
    const HYD_ContinuousAbsoluteContext* ctx,
    const HYD_MotionSegment* approachSegment) {
    HYD_MotionSegment seg;

    memset(&seg, 0, sizeof(seg));
    if (fb == NULL || ctx == NULL || approachSegment == NULL) {
        return seg;
    }

    seg = *approachSegment;
    seg.mode = HYD_MODE_SPEED_RAMP;
    seg.endCondition = HYD_END_MANUAL;
    seg.direction = ctx->sustainDirection;
    seg.planner = HYD_PLANNER_TIME_BASED;
    seg.maxVelocity = fabs(ctx->sustainVelocity);
    seg.velocityToFlowGain = fb->_params.velocityToFlowGain;
    HYD_ApplyVelocityToFlowGainResolution(fb, &seg);
    seg.maxFlow = fb->_params.maxFlow;
    seg.maxPressure = ctx->effectivePressureLimit;
    return seg;
}

static HYD_BOOL HYD_TryCreateDirectBlendContext(HYD_MotionControlFB* fb,
                                                HYD_BufferMode bufferMode,
                                                const HYD_MotionSegment* pendingSegment) {
    HYD_REAL selectedVelocity;
    HYD_REAL tolerance;

    if (fb == NULL || pendingSegment == NULL) {
        return false;
    }

    HYD_ClearDirectBlendContext(fb);

    if (!HYD_IsDirectBlendMode(bufferMode) ||
        !fb->_activeSegmentValid ||
        fb->_activeSegmentSource != HYD_SEGMENT_SOURCE_DIRECT ||
        fb->_directOwnerKind != HYD_DIRECT_CMD_MOVE_ABSOLUTE ||
        HYD_InferDirectCommandKindFromSegment(pendingSegment) != HYD_DIRECT_CMD_MOVE_ABSOLUTE ||
        !HYD_IsFinitePositionSegment(&fb->_activeSegment) ||
        !HYD_IsFinitePositionSegment(pendingSegment) ||
        !HYD_AreBlendDirectionsCompatible(fb, &fb->_activeSegment, pendingSegment)) {
        return false;
    }

    selectedVelocity = HYD_SelectDirectBlendVelocity(bufferMode,
                                                    &fb->_activeSegment,
                                                    pendingSegment);
    if (selectedVelocity <= 0.0) {
        return false;
    }

    tolerance = HYD_ResolveDirectBlendSwitchTolerance(&fb->_activeSegment,
                                                      selectedVelocity);

    fb->_directBlendContext.active = true;
    fb->_directBlendContext.bufferMode = bufferMode;
    fb->_directBlendContext.blendVelocity = selectedVelocity;
    fb->_directBlendContext.switchPosition = fb->_activeSegment.targetPosition;
    fb->_directBlendContext.switchTolerance = tolerance;
    return true;
}

static void HYD_RecordDirectExecutionCompleted(HYD_MotionControlFB* fb) {
    if (fb == NULL) {
        return;
    }

    fb->_directCompletedTicket.ticket = fb->_executionId;
    fb->_directCompletedTicket.kind = fb->_directOwnerKind;
    fb->_directCompletedTicket.consumed = false;
    fb->_directCompletedTicket.positionReached = fb->_directContinuousAbsolute.positionReachedLatched;
    fb->_directCompletedTicket.inEndVelocity = fb->_directContinuousAbsolute.inEndVelocityLatched;
}

static void HYD_RecordPreemptedDirectTicket(HYD_MotionControlFB* fb,
                                            uint16_t ticket,
                                            HYD_DirectCommandKind kind) {
    if (fb == NULL || ticket == 0U || kind == HYD_DIRECT_CMD_NONE) {
        return;
    }

    if (fb->_directPreemptedCount == HYD_DIRECT_PREEMPTED_HISTORY_CAPACITY) {
        memmove(&fb->_directPreemptedTickets[0],
                &fb->_directPreemptedTickets[1],
                sizeof(fb->_directPreemptedTickets[0]) *
                (HYD_DIRECT_PREEMPTED_HISTORY_CAPACITY - 1U));
        fb->_directPreemptedCount--;
    }

    fb->_directPreemptedTickets[fb->_directPreemptedCount].ticket = ticket;
    fb->_directPreemptedTickets[fb->_directPreemptedCount].kind = kind;
    fb->_directPreemptedCount++;
}

static void HYD_DiscardPendingDirectSlot(HYD_MotionControlFB* fb) {
    if (fb == NULL || !fb->_directPendingValid) {
        return;
    }

    HYD_RecordPreemptedDirectTicket(fb,
                                    fb->_directOwnerTicket,
                                    fb->_directPendingKind);
    HYD_ClearDirectPendingSlot(fb);
}

static HYD_BOOL HYD_ShouldCutoverDirectBlend(const HYD_MotionControlFB* fb,
                                             const HYD_MotionSegment* segment) {
    HYD_MotionDirection direction;
    HYD_REAL tolerance;

    if (fb == NULL || segment == NULL ||
        !fb->_directBlendContext.active ||
        !fb->_directPendingValid ||
        fb->_activeSegmentSource != HYD_SEGMENT_SOURCE_DIRECT ||
        fb->_directOwnerKind != HYD_DIRECT_CMD_MOVE_ABSOLUTE) {
        return false;
    }

    direction = HYD_Segment_ResolveDirection(segment, &fb->AXIS_REF,
                                              fb->_lastActiveDirection);
    if (segment->direction == HYD_DIRECTION_SHORTEST_WAY &&
        direction != HYD_DIRECTION_EXTEND &&
        direction != HYD_DIRECTION_RETRACT) {
        if (fb->STATE.plannedDirection == HYD_DIRECTION_EXTEND ||
            fb->STATE.plannedDirection == HYD_DIRECTION_RETRACT) {
            direction = fb->STATE.plannedDirection;
        } else if (fb->_plannerState.lastTargetVelocity > 0.0f) {
            direction = HYD_DIRECTION_EXTEND;
        } else if (fb->_plannerState.lastTargetVelocity < 0.0f) {
            direction = HYD_DIRECTION_RETRACT;
        }
    }
    tolerance = fb->_directBlendContext.switchTolerance;
    if (tolerance <= 0.0) {
        tolerance = HYD_Segment_GetPositionTolerance(segment);
    }

    switch (direction) {
        case HYD_DIRECTION_EXTEND:
            return fb->AXIS_REF.position >=
                fb->_directBlendContext.switchPosition - tolerance;
        case HYD_DIRECTION_RETRACT:
            return fb->AXIS_REF.position <=
                fb->_directBlendContext.switchPosition + tolerance;
        default:
            return false;
    }
}

void HYD_ClearDirectPendingSlot(HYD_MotionControlFB* fb) {
    if (fb == NULL) {
        return;
    }

    fb->_directPendingValid = false;
    memset(&fb->_directPendingSegment, 0, sizeof(fb->_directPendingSegment));
    fb->_directPendingKind = HYD_DIRECT_CMD_NONE;
    HYD_ClearContinuousAbsoluteContext(&fb->_directPendingContinuousAbsolute);
    fb->_directPendingBufferMode = HYD_BUFFER_MODE_ABORT;
    HYD_ClearDirectBlendContext(fb);
}

static HYD_BOOL HYD_IsSegmentEndlessForBuffering(const HYD_MotionSegment* segment) {
    if (segment == NULL) {
        return true;
    }

    if (segment->mode == HYD_MODE_SPEED_RAMP &&
        segment->endCondition == HYD_END_MANUAL) {
        return true;
    }

    if (segment->mode == HYD_MODE_PRESSURE_CLOSED_LOOP &&
        segment->endCondition == HYD_END_MANUAL) {
        return true;
    }

    return false;
}

static HYD_BOOL HYD_QueuePendingCommand(HYD_MotionControlFB* fb,
                                        HYD_FbCommand command,
                                        HYD_UINT segmentIndex,
                                        HYD_TIME timestamp) {
    if (fb == NULL) {
        return false;
    }

    if (command == HYD_CMD_ABORT) {
        fb->_pendingCommand = command;
        fb->_pendingCommandSegmentIndex = segmentIndex;
        fb->_pendingCommandTimestamp = timestamp;
        return true;
    }

    if (fb->_pendingCommand != HYD_CMD_NONE) {
        return false;
    }

    fb->_pendingCommand = command;
    fb->_pendingCommandSegmentIndex = segmentIndex;
    fb->_pendingCommandTimestamp = timestamp;
    return true;
}


static void HYD_PrepareRecipeLoadState(HYD_MotionControlFB* fb) {
    if (fb == NULL) {
        return;
    }

    HYD_ResetReadyContextPreview(fb);
    fb->_segmentStartTime = 0.0;
    fb->_holdStateTime = 0.0;
    fb->_simSegmentStartTick = 0U;
    fb->_simHoldStartTick = 0U;
    fb->_simStopStartTick = 0U;
    fb->_simDecelStartTick = 0U;
    fb->_simCompletionCandidateStartTick = 0U;
    fb->_lastCommandedFlow = 0.0;
    fb->_activeSegmentValid = false;
    fb->_startSegmentSignalPrev = false;
    HYD_SafetyStateManager_ResetRuntimeActuation(fb);
    HYD_ClearPendingCommand(fb);
    HYD_ClearDirectPendingSlot(fb);
    HYD_ClearStartCommandInput(fb);
    HYD_StateReporter_SetIdleState(fb, false, false);
    HYD_StateReporter_SetSegmentSource(fb, HYD_SEGMENT_SOURCE_NONE);
    HYD_StateReporter_ClearSegmentTag(fb);
}

static HYD_DirectCommandKind HYD_InferDirectCommandKindFromSegment(const HYD_MotionSegment* segment) {
    if (segment == NULL) {
        return HYD_DIRECT_CMD_NONE;
    }

    if (segment->mode == HYD_MODE_POSITION &&
        segment->endCondition == HYD_END_POSITION) {
        return HYD_DIRECT_CMD_MOVE_ABSOLUTE;
    }

    if (segment->mode == HYD_MODE_SPEED_RAMP) {
        return HYD_DIRECT_CMD_MOVE_VELOCITY;
    }

    if (segment->mode == HYD_MODE_PRESSURE_CLOSED_LOOP) {
        return HYD_DIRECT_CMD_PRESSURE_HANDLE;
    }

    return HYD_DIRECT_CMD_NONE;
}

/* Apply live-update flags to a segment in-place. Returns false if the
 * requested update is incompatible with the segment mode. */
static HYD_BOOL HYD_ApplyLiveUpdateOverrides(const HYD_LiveUpdateRequest* request,
                                             HYD_MotionSegment* seg) {
    if ((request->flags & HYD_LIVE_UPDATE_TARGET_POSITION) != 0U) {
        if (seg->mode != HYD_MODE_POSITION) {
            return false;
        }
        seg->targetPosition = request->targetPosition;
    }

    if ((request->flags & HYD_LIVE_UPDATE_MAX_VELOCITY) != 0U) {
        if (seg->mode != HYD_MODE_POSITION &&
            seg->mode != HYD_MODE_SPEED_RAMP) {
            return false;
        }
        seg->maxVelocity = request->maxVelocity;
    }

    if ((request->flags & HYD_LIVE_UPDATE_ACCELERATION) != 0U) {
        if (seg->mode != HYD_MODE_POSITION &&
            seg->mode != HYD_MODE_SPEED_RAMP) {
            return false;
        }
        if (!HYD_IsValidMotionTimeMs(request->maxAcceleration)) {
            return false;
        }
        seg->maxAcceleration = HYD_NormalizeMotionTimeMs(request->maxAcceleration);
    }

    if ((request->flags & HYD_LIVE_UPDATE_DECELERATION) != 0U) {
        if (seg->mode != HYD_MODE_POSITION &&
            seg->mode != HYD_MODE_SPEED_RAMP) {
            return false;
        }
        if (!HYD_IsValidMotionTimeMs(request->maxDeceleration)) {
            return false;
        }
        seg->maxDeceleration = HYD_NormalizeMotionTimeMs(request->maxDeceleration);
    }

    if ((request->flags & HYD_LIVE_UPDATE_MAX_PRESSURE) != 0U) {
        seg->maxPressure = request->maxPressure;
    }

    if ((request->flags & HYD_LIVE_UPDATE_MAX_FLOW) != 0U) {
        if (seg->mode != HYD_MODE_PRESSURE_CLOSED_LOOP ||
            !isfinite(request->maxFlow) || request->maxFlow <= 0.0f) {
            return false;
        }
        seg->maxFlow = request->maxFlow;
    }

    if ((request->flags & HYD_LIVE_UPDATE_TARGET_PRESSURE) != 0U) {
        if (seg->mode != HYD_MODE_PRESSURE_CLOSED_LOOP) {
            return false;
        }
        seg->targetPressure = request->targetPressure;
    }

    if ((request->flags & HYD_LIVE_UPDATE_PRESSURE_RAMP_RATE) != 0U) {
        if (seg->mode != HYD_MODE_PRESSURE_CLOSED_LOOP) {
            return false;
        }
        if (!HYD_IsValidPressureTimeMs(request->pressureRampRate)) {
            return false;
        }
        seg->pressureRampRate = HYD_NormalizePressureTimeMs(request->pressureRampRate);
    }

    if ((request->flags & HYD_LIVE_UPDATE_DIRECTION) != 0U) {
        if (seg->mode == HYD_MODE_PRESSURE_CLOSED_LOOP) {
            return false;
        }
        seg->direction = request->direction;
    }

    return true;
}

/* Reset all diagnostic criteria state and re-configure thresholds for a
 * newly started segment. Shared by HYD_BeginSegment and the
 * CONTINUOUSUPDATE re-activation path. */
static void HYD_ResetCriteriaForSegment(HYD_MotionControlFB* fb,
                                        const HYD_MotionSegment* segment) {
    HYD_REAL pTol, fTol, vTol, posTol;
    HYD_TIME tLim;

    HYD_ErrorMonitor_Reset(&fb->_errorMonitor);
    HYD_DiagnosticCriteria_ResetState(&fb->_pressureCriteriaState);
    HYD_DiagnosticCriteria_ResetState(&fb->_pressureCeilingCriteriaState);
    HYD_DiagnosticCriteria_ResetState(&fb->_flowCriteriaState);
    HYD_DiagnosticCriteria_ResetState(&fb->_velocityCriteriaState);
    HYD_DiagnosticCriteria_ResetState(&fb->_positionCriteriaState);
    HYD_DiagnosticCriteria_ResetState(&fb->_timeoutCriteriaState);
    HYD_OutputLimiter_ResetState(&fb->_limiterState);
    fb->_isSwitchPhase = true;

    pTol = HYD_Segment_GetPressureTolerance(segment);
    fTol = HYD_Segment_GetFlowTolerance(segment);
    vTol = HYD_Segment_GetVelocityTolerance(segment);
    posTol = HYD_Segment_GetPositionTolerance(segment);
    /* Timeout is a motion-completion watchdog. Pressure closed-loop segments
     * are hold/settle phases, so their duration is an end condition and must
     * never arm HYD_DIAG_CODE_TIMEOUT. */
    tLim = (segment->mode == HYD_MODE_PRESSURE_CLOSED_LOOP)
        ? 0.0 : HYD_Segment_GetTimeoutLimit(segment);

    if (segment->mode == HYD_MODE_PRESSURE_CLOSED_LOOP && pTol > 0.0) {
        HYD_ConfigureSegmentCriteria(&fb->_pressureCriteria, pTol,
                                      HYD_DIAG_CODE_OVER_PRESSURE,
                                      HYD_PROTECTION_ACTION_DERATE);
    }
    if (fTol > 0.0) {
        HYD_ConfigureSegmentCriteria(&fb->_flowCriteria, fTol,
                                      HYD_DIAG_CODE_FLOW_DEVIATION,
                                      HYD_PROTECTION_ACTION_DERATE);
    }
    if (vTol > 0.0) {
        HYD_ConfigureSegmentCriteria(&fb->_velocityCriteria, vTol,
                                      HYD_DIAG_CODE_VELOCITY_DEVIATION,
                                      HYD_PROTECTION_ACTION_WARNING);
    }
    if (posTol > 0.0) {
        HYD_ConfigureSegmentCriteria(&fb->_positionCriteria, posTol,
                                      HYD_DIAG_CODE_POSITION_DEVIATION,
                                      HYD_PROTECTION_ACTION_WARNING);
    }
    if (tLim > 0.0) {
        HYD_ConfigureSegmentCriteria(&fb->_timeoutCriteria, tLim,
                                      HYD_DIAG_CODE_TIMEOUT,
                                      HYD_PROTECTION_ACTION_STOP);
        fb->_timeoutCriteria.severity = HYD_DIAG_SEVERITY_FAULT;
        if (fb->_timeoutCriteria.startupSuppressTime >= tLim) {
            fb->_timeoutCriteria.startupSuppressTime = tLim * 0.5;
        }
        if (fb->_timeoutCriteria.switchSuppressTime >= tLim) {
            fb->_timeoutCriteria.switchSuppressTime = 0.0;
        }
    } else {
        /* No watchdog is armed for this segment. This also clears a
         * previously armed position/speed timeout during a pressure handover. */
        fb->_timeoutCriteria.baseThreshold = 0.0;
    }

    fb->_switchSuppressEndTime = fb->_pressureCriteria.startupSuppressTime +
                                  fb->_pressureCriteria.switchSuppressTime;
}

/* Diagnostic reporting moved into StateReporter (see state_reporter.c). */

static HYD_BOOL HYD_ValidateNextRequest(const HYD_MotionControlFB* fb,
                                        HYD_DiagnosticCode* code) {
    HYD_FbState effectiveState;

    if (fb == NULL) {
        return false;
    }

    effectiveState = HYD_MotionValidator_ResolveEffectiveFbState(fb);
    if (!HYD_MotionValidator_UsesRecipeSource(fb)) {
        if (code != NULL) {
            *code = HYD_DIAG_CODE_COMMAND_NOT_ALLOWED;
        }
        return false;
    }

    if (fb->RECIPE_SIZE == 0U) {
        if (code != NULL) {
            *code = HYD_DIAG_CODE_NO_RECIPE;
        }
        return false;
    }

    if (effectiveState == HYD_FB_STATE_DONE) {
        if (code != NULL) {
            *code = HYD_DIAG_CODE_RECIPE_ALREADY_FINISHED;
        }
        return false;
    }

    if (effectiveState == HYD_FB_STATE_STARTING || effectiveState == HYD_FB_STATE_RUNNING) {
        if (code != NULL) {
            *code = HYD_DIAG_CODE_SEGMENT_NOT_COMPLETED;
        }
        return false;
    }

    if (!HYD_IsCommandAllowedInState(HYD_CMD_NEXT, effectiveState)) {
        if (code != NULL) {
            *code = HYD_DIAG_CODE_COMMAND_NOT_ALLOWED;
        }
        return false;
    }

    if (!fb->SEGMENT_COMPLETED) {
        if (code != NULL) {
            *code = HYD_DIAG_CODE_SEGMENT_NOT_COMPLETED;
        }
        return false;
    }

    return true;
}

static HYD_BOOL HYD_PrimeSegmentControllers(HYD_MotionControlFB* fb,
                                            const HYD_MotionSegment* segment,
                                            HYD_TIME timestamp,
                                            HYD_BOOL allowFlowCarryover) {
    HYD_REAL initialPressureControlOutput;
    HYD_TIME controllerTime;
    HYD_REAL trackingFlowReference;
    HYD_MotionPlannerState carriedPlannerState;
    HYD_BOOL preserveMotionPlannerState;

    if (fb == NULL || segment == NULL) {
        return false;
    }

    if (segment->mode == HYD_MODE_PRESSURE_CLOSED_LOOP &&
        HYD_MotionControlFB_GetPressureModeMaxFlow(fb) <= 0.0f) {
        HYD_StateReporter_ReportFault(fb,
                        HYD_DIAG_CODE_RUNTIME_CONFIG_INVALID,
                        timestamp,
                        segment,
                        &fb->STATE.references);
        return false;
    }

    carriedPlannerState = fb->_plannerState;
    preserveMotionPlannerState = allowFlowCarryover &&
        HYD_IsPlannerMotionMode(fb->_previousSegmentMode) &&
        HYD_IsPlannerMotionMode(segment->mode) &&
        (fabs(carriedPlannerState.lastTargetVelocity) > 0.0 ||
         carriedPlannerState.transitionTimeMs > 0.0 ||
         fabs(fb->STATE.plannedFlow) > 0.0);

    fb->_isDecelerating = false;
    fb->_decelStartTime = 0.0;
    fb->_simDecelStartTick = 0U;
    fb->_decelStartVel = 0.0;
    fb->_completionCandidateStartTime = 0.0;
    fb->_completionCandidateActive = false;
    fb->_simCompletionCandidateStartTick = 0U;
    fb->STATE.vpTransferReady = false;
    fb->STATE.vpTransferReason = (HYD_UINT8)HYD_VP_TRANSFER_REASON_NONE;
    /* Seed controller timebases from the segment start timestamp so the first
     * running cycle sees the elapsed wall-clock time since start, even when
     * the START command is consumed in a later scan. */
    controllerTime = timestamp;
    if (HYD_UseSimulationFixedStep(fb)) {
        controllerTime = 0.0;
    }
    fb->_lastFeedbackTimestamp = controllerTime;
    fb->_simLastFeedbackTick = fb->_simTick;
    fb->_motionPrevPosition = fb->AXIS_REF.position;
    if (!allowFlowCarryover) {
        fb->_motionRate = 0.0f;
    }
    HYD_RampController_Init(&fb->_rampController, fb->AXIS_REF.pressure, controllerTime);
    /* Sprint 2/3: Carry over velocity/flow state for bumpless transitions only
     * when the caller explicitly allows continuity seeding.
     * P->V: invert the current actuator flow through the mechanism mapping
     * S->S: retain lastTargetVelocity from previous segment
     * V->P: preserve flow for pressure controller initialization (Sprint 3)
     * Position->P: preserve flow for pressure controller initialization (Sprint 3)
     *
     * Fresh starts after Stop / restart / direction-flip pass
     * allowFlowCarryover=false and must begin from zero. */
    {
        HYD_REAL carriedVelocity = 0.0;
        HYD_REAL carriedFlow = 0.0;
        HYD_BOOL doCarryover = false;

        if (allowFlowCarryover && segment->mode == HYD_MODE_SPEED_RAMP) {
            if (fb->_previousSegmentMode == HYD_MODE_PRESSURE_CLOSED_LOOP) {
                if (fb->_lastCommandedFlow > 0.0) {
                    HYD_DiagnosticCode mapCode = HYD_DIAG_CODE_NONE;
                    if (!HYD_MotionControlFB_MapActuatorFlowToTemplateVelocity(
                            fb, segment, fb->_lastCommandedFlow,
                            &carriedVelocity, &mapCode)) {
                        HYD_ReportKinematicsRuntimeFault(
                            fb, mapCode, segment, &fb->STATE.references);
                        return false;
                    }
                    carriedFlow = fb->_lastCommandedFlow;
                    doCarryover = true;
                }
            } else if (fb->_previousSegmentMode == HYD_MODE_SPEED_RAMP) {
                if (fabs(fb->_plannerState.lastTargetVelocity) > 0.0) {
                    carriedVelocity = fabs(fb->_plannerState.lastTargetVelocity);
                    carriedFlow = fb->_plannerState.lastTargetFlow;
                    doCarryover = true;
                }
            } else if (fb->_previousSegmentMode == HYD_MODE_POSITION) {
                /* Position->Speed: preserve any active motion state */
                if (fabs(fb->_plannerState.lastTargetVelocity) > 0.0) {
                    carriedVelocity = fabs(fb->_plannerState.lastTargetVelocity);
                    carriedFlow = fb->_plannerState.lastTargetFlow;
                    doCarryover = true;
                }
            }
        } else if (allowFlowCarryover && segment->mode == HYD_MODE_PRESSURE_CLOSED_LOOP) {
            /* Sprint 3: V->P and Position->P carryover to prevent pump speed spike */
            if (fb->_previousSegmentMode == HYD_MODE_SPEED_RAMP ||
                fb->_previousSegmentMode == HYD_MODE_POSITION) {
                /* 限压生效时规划流量高于实际执行流量（spec 2026-11-26 §4.5）：
                 * 优先取上一拍实际执行流量；为 0 时（未记录，或限压已把实际流量压到 0）退回规划流量，后者见 spec §11。 */
                carriedFlow = fb->_lastCommandedFlow;
                if (carriedFlow <= 0.0) {
                    carriedFlow = fb->_plannerState.lastTargetFlow;
                }
                if (carriedFlow > 0.0) {
                    doCarryover = true;
                }
            } else if (fb->_previousSegmentMode == HYD_MODE_PRESSURE_CLOSED_LOOP) {
                /* P->P: preserve pressure controller's last flow */
                carriedFlow = fb->_lastCommandedFlow;
                if (carriedFlow > 0.0) {
                    doCarryover = true;
                }
            }
        } else if (allowFlowCarryover && segment->mode == HYD_MODE_POSITION) {
            /* Sprint 3: P->Position carryover to prevent pump speed spike during
             * pressure-to-position transition (e.g., pack to ejection/cooling) */
            if (fb->_previousSegmentMode == HYD_MODE_PRESSURE_CLOSED_LOOP) {
                /* Pressure->Position: reverse-map flow to velocity */
                if (fb->_lastCommandedFlow > 0.0) {
                    HYD_DiagnosticCode mapCode = HYD_DIAG_CODE_NONE;
                    if (!HYD_MotionControlFB_MapActuatorFlowToTemplateVelocity(
                            fb, segment, fb->_lastCommandedFlow,
                            &carriedVelocity, &mapCode)) {
                        HYD_ReportKinematicsRuntimeFault(
                            fb, mapCode, segment, &fb->STATE.references);
                        return false;
                    }
                    carriedFlow = fb->_lastCommandedFlow;
                    doCarryover = true;
                }
            } else if (fb->_previousSegmentMode == HYD_MODE_SPEED_RAMP ||
                       fb->_previousSegmentMode == HYD_MODE_POSITION) {
                /* V->Position or Position->Position: preserve velocity state */
                if (fabs(fb->_plannerState.lastTargetVelocity) > 0.0) {
                    carriedVelocity = fabs(fb->_plannerState.lastTargetVelocity);
                    carriedFlow = fb->_plannerState.lastTargetFlow;
                    doCarryover = true;
                }
            }
        }

        memset(&fb->_plannerState, 0, sizeof(fb->_plannerState));

        if (preserveMotionPlannerState) {
            fb->_plannerState = carriedPlannerState;
        } else if (doCarryover && (segment->mode == HYD_MODE_SPEED_RAMP || segment->mode == HYD_MODE_POSITION)) {
            fb->_plannerState.lastTargetVelocity = carriedVelocity;
            fb->_plannerState.lastTargetFlow = carriedFlow;
            fb->_plannerState.initialized = true;
        }

        /* Sprint 3: Use carried flow to seed trackingFlowReference for pressure mode.
         * This ensures pressure controller initialization reflects the actual motion
         * state before the V->P or Position->P transition, preventing pump speed
         * from dropping to 0 RPM during mode change. */
        trackingFlowReference = HYD_MotionUtils_AbsReal(fb->AXIS_REF.flow);
        if (trackingFlowReference <= 0.0 && allowFlowCarryover) {
            trackingFlowReference = fb->_lastCommandedFlow;
        }
        if (doCarryover && segment->mode == HYD_MODE_PRESSURE_CLOSED_LOOP && carriedFlow > 0.0) {
            trackingFlowReference = carriedFlow;
        }
    }

    initialPressureControlOutput = segment->targetFlow;
    if (segment->mode == HYD_MODE_PRESSURE_CLOSED_LOOP && trackingFlowReference > 0.0) {
        initialPressureControlOutput = trackingFlowReference;
    }
    if (segment->mode == HYD_MODE_PRESSURE_CLOSED_LOOP) {
        initialPressureControlOutput = HYD_MotionUtils_MinReal(
            initialPressureControlOutput,
            HYD_ResolvePressureOutputMax(fb, segment));
    } else {
        initialPressureControlOutput = HYD_MotionUtils_MinReal(
            initialPressureControlOutput,
            segment->maxFlow);
    }
    if (initialPressureControlOutput < 0.0) {
        initialPressureControlOutput = 0.0;
    }

    HYD_PressureController_InitState(&fb->_pressureController,
                                     fb->AXIS_REF.pressure,
                                     initialPressureControlOutput,
                                     controllerTime);
    /* Parameter 43 (spec 2026-12-05 §4.2): the notch starts at the measured pressure. */
    HYD_PressureController_ConfigureNotch(&fb->_pressureController,
                                          fb->_params.pressureNotchHz,
                                          fb->AXIS_REF.pressure);
    /* Spec 4.5: no ripple output while a new segment rises; the learned
     * coefficients carry over. */
    fb->_pressureRippleComp.fade = 0.0;
    fb->_pressureRippleComp.holdTime = 0.0;
    fb->_pressureRippleComp.lastClipped = false;
    if (segment->mode == HYD_MODE_PRESSURE_CLOSED_LOOP && trackingFlowReference > 0.0) {
        HYD_PressureController_RequestTracking(&fb->_pressureController, initialPressureControlOutput);
    }
    return true;
}

static void HYD_AdvanceExecutionId(HYD_MotionControlFB* fb) {
    ++fb->_executionId;
    if ((uint16_t)fb->_executionId == 0U) {
        ++fb->_executionId;
    }
}

static HYD_BOOL HYD_BeginSegment(HYD_MotionControlFB* fb,
                                 size_t segmentIndex,
                                 HYD_TIME timestamp,
                                 const HYD_REAL* referencePosition) {
    HYD_DiagnosticCode code = HYD_DIAG_CODE_NONE;
    HYD_BOOL preserveFlowCarryover;
    HYD_BOOL startContextValid;
    const HYD_MotionSegment* sourceSegment;
    size_t resolvedSegmentIndex;
    HYD_SegmentSource resolvedSource;

    if (fb == NULL) {
        return false;
    }

    if (referencePosition != NULL) {
        startContextValid = HYD_MotionValidator_ValidateStartRequestAtPosition(
            fb, segmentIndex, *referencePosition, &code);
    } else {
        startContextValid = HYD_MotionValidator_ValidateStartRequest(
            fb, segmentIndex, &code);
    }
    if (!startContextValid) {
        HYD_SafetyStateManager_ApplyIdleState(fb, false, false);
        HYD_ResetReadyContextPreview(fb);
        HYD_StateReporter_ReportDiagnostic(fb,
                           code,
                           HYD_DIAG_SEVERITY_WARNING,
                           timestamp,
                           HYD_ResolveStartSourceSegment(fb, segmentIndex, NULL, NULL),
                           NULL);
        return false;
    }

    preserveFlowCarryover = fb->SEGMENT_COMPLETED;
    sourceSegment = HYD_ResolveStartSourceSegment(fb,
                                                  segmentIndex,
                                                  &resolvedSegmentIndex,
                                                  &resolvedSource);
    if (sourceSegment == NULL) {
        HYD_StateReporter_ReportFault(fb,
                          HYD_DIAG_CODE_INTERNAL_ERROR,
                          timestamp,
                          NULL,
                          &fb->STATE.references);
        return false;
    }

    HYD_SafetyStateManager_ResetRuntimeActuation(fb);
    HYD_StateReporter_ApplySafeOutputs(fb);
    HYD_StateReporter_ResetTransitionFlags(fb);

    /* Save previous segment mode for bumpless carry-over before overwriting */
    if (fb->_activeSegmentValid) {
        fb->_previousSegmentMode = fb->_activeSegment.mode;
    }

    fb->_activeSegment = *sourceSegment;
    fb->_activeSegmentValid = true;
    fb->_activeSegmentSource = resolvedSource;

    /* Resolve velocityToFlowGain: cylinderConfig > segment explicit > existing fallback */
    HYD_ApplyVelocityToFlowGainResolution(fb, &fb->_activeSegment);
    fb->STATE.currentSegmentIndex = resolvedSegmentIndex;
    fb->_segmentStartTime = timestamp;
    fb->_simSegmentStartTick = fb->_simTick;
    fb->_holdStateTime = 0.0;
    fb->_simHoldStartTick = 0U;
    fb->_simStopStartTick = 0U;
    fb->_segmentChangedFlag = true;
    fb->SEGMENT_COMPLETED = false;

    /* Reset diagnostic criteria layer for new segment */
    HYD_ResetCriteriaForSegment(fb, sourceSegment);

    if (!HYD_PrimeSegmentControllers(fb, &fb->_activeSegment, timestamp,
                                     preserveFlowCarryover)) {
        return false;
    }

    HYD_StateReporter_SetSegmentTag(fb, fb->_activeSegment.segmentTag);
    HYD_StateReporter_SetSegmentSource(fb, resolvedSource);
    HYD_StateReporter_ClearCurrentDiagnostic(fb);
    HYD_StateReporter_SetActive(fb, true);
    HYD_StateReporter_SetFinished(fb, false);
    HYD_StateReporter_SetFault(fb, false);
    HYD_StateReporter_SetStatus(fb, HYD_STATUS_RUNNING);
    HYD_StateReporter_SetPlannedDirection(fb, fb->_activeSegment.direction);
    HYD_StateReporter_SetFbState(fb, HYD_FB_STATE_STARTING);

    /* 更新轴方向记忆（用于 CURRENT 方向解析） */
    if (fb->_activeSegment.direction != HYD_DIRECTION_HOLD) {
        HYD_MotionDirection resolved = HYD_Segment_ResolveDirection(
            &fb->_activeSegment, &fb->AXIS_REF, fb->_lastActiveDirection);
        if (resolved == HYD_DIRECTION_POSITIVE || resolved == HYD_DIRECTION_NEGATIVE) {
            fb->_lastActiveDirection = resolved;
        }
    }

    HYD_AdvanceExecutionId(fb);
    if (resolvedSource == HYD_SEGMENT_SOURCE_DIRECT) {
        fb->_directOwnerKind = HYD_InferDirectCommandKindFromSegment(sourceSegment);
        fb->_directSessionState = HYD_DIRECT_SESSION_RUNNING;
        fb->_directOwnerTicket = (uint16_t)fb->_executionId;
    } else {
        fb->_directOwnerTicket = 0U;
        fb->_directOwnerKind = HYD_DIRECT_CMD_NONE;
        fb->_directSessionState = HYD_DIRECT_SESSION_IDLE;
    }
    return true;
}

static HYD_BOOL HYD_AdvanceToNextSegment(HYD_MotionControlFB* fb,
                                         HYD_TIME timestamp) {
    if (fb == NULL) {
        return false;
    }

    if (!HYD_MotionValidator_UsesRecipeSource(fb)) {
        HYD_StateReporter_ReportDiagnostic(fb,
                                           HYD_DIAG_CODE_COMMAND_NOT_ALLOWED,
                                           HYD_DIAG_SEVERITY_WARNING,
                                           timestamp,
                                           &fb->_activeSegment,
                                           &fb->STATE.references);
        return false;
    }

    if (fb->STATE.currentSegmentIndex + 1U < fb->RECIPE_SIZE) {
        return HYD_BeginSegment(fb, fb->STATE.currentSegmentIndex + 1U, timestamp, NULL);
    }

    HYD_SafetyStateManager_ApplyIdleState(fb, true, true);
    HYD_StateReporter_ClearSegmentTag(fb);
    HYD_StateReporter_SetSegmentSource(fb, HYD_SEGMENT_SOURCE_NONE);
    HYD_ResetReadyContextPreview(fb);
    HYD_StateReporter_ClearCurrentDiagnostic(fb);
    return true;
}

static HYD_BOOL HYD_StartPendingDirectSlot(HYD_MotionControlFB* fb,
                                           HYD_TIME timestamp,
                                           HYD_BOOL preservePlannerState) {
    HYD_MotionSegment segment;
    HYD_DirectCommandKind pendingKind;
    HYD_ContinuousAbsoluteContext pendingContinuousAbsolute;
    HYD_DirectContinuityState continuityState;
    HYD_BOOL savedUseRecipe;

    if (fb == NULL || !fb->_directPendingValid) {
        return false;
    }

    segment = fb->_directPendingSegment;
    pendingKind = fb->_directPendingKind;
    HYD_CopyContinuousAbsoluteContext(&pendingContinuousAbsolute,
                                      &fb->_directPendingContinuousAbsolute);
    memset(&continuityState, 0, sizeof(continuityState));
    if (preservePlannerState) {
        HYD_CaptureDirectContinuityState(fb, &continuityState, false);
    }
    HYD_ClearDirectPendingSlot(fb);

    savedUseRecipe = fb->USE_RECIPE;
    fb->DIRECT_SEGMENT = segment;
    fb->DIRECT_SEGMENT_VALID = true;
    fb->USE_RECIPE = false;
    /* Direct takeover invalidates any outer recipe MoveProfile's ownership
     * batch — bump _recipeBatchId BEFORE BeginSegment so that the IEC adapter
     * sees the recipe batch id change in the same scan that the source
     * transitions to DIRECT. */
    fb->_recipeBatchId++;
    if (!HYD_BeginSegment(fb, 0U, timestamp, NULL)) {
        fb->USE_RECIPE = savedUseRecipe;
        return false;
    }
    fb->_directOwnerKind = pendingKind;
    HYD_CopyContinuousAbsoluteContext(&fb->_directContinuousAbsolute,
                                      &pendingContinuousAbsolute);
    fb->_directContinuousAbsolute.ownerTicket = fb->_directOwnerTicket;
    if (preservePlannerState) {
        /* Blended cutover stays inside one continuous motion command stream.
         * HYD_BeginSegment routes through safe-output reset; restore the last
         * published motion state so the successor starts from the carried
         * velocity instead of one scan of zeroed references. */
        HYD_RestoreDirectContinuityState(fb, &continuityState);
    }
    /* crossing 求值须读取恢复后的 planner state（携带的前置段加速锚定） */
    if (pendingKind == HYD_DIRECT_CMD_MOVE_CONTINUOUS_ABSOLUTE &&
        fb->_directContinuousAbsolute.valid) {
        fb->_directContinuousAbsolute.crossingVelocity =
            HYD_ResolveContinuousAbsoluteCrossingVelocity(fb,
                                                          &fb->_directContinuousAbsolute,
                                                          &fb->_activeSegment);
        HYD_AnchorContinuousAbsoluteFlowRamp(fb, &fb->_directContinuousAbsolute,
                                             &fb->_activeSegment);
    }
    fb->USE_RECIPE = savedUseRecipe;
    return true;
}

static void HYD_EnterHoldNow(HYD_MotionControlFB* fb,
                             HYD_TIME timestamp) {
    if (fb == NULL) {
        return;
    }

    if (!fb->_activeSegmentValid) {
        HYD_StateReporter_ReportFault(fb,
                        HYD_DIAG_CODE_INTERNAL_ERROR,
                        timestamp,
                        NULL,
                        &fb->STATE.references);
        return;
    }

    fb->_holdStateTime = timestamp;
    fb->_simHoldStartTick = fb->_simTick;
    fb->_motionRate = 0.0f;
    fb->_lastFeedbackTimestamp = HYD_GetControlTimestamp(fb);
    fb->_simLastFeedbackTick = fb->_simTick;
    HYD_StateReporter_SetSegmentTag(fb, fb->_activeSegment.segmentTag);
    HYD_StateReporter_SetSegmentSource(fb, fb->_activeSegmentSource);
    HYD_StateReporter_SetHoldState(fb);
}

static HYD_BOOL HYD_ResumeHeldSegment(HYD_MotionControlFB* fb,
                                      HYD_TIME timestamp) {
    HYD_TIME holdDuration;

    if (fb == NULL) {
        return false;
    }

    if (!fb->_activeSegmentValid) {
        HYD_StateReporter_ReportFault(fb,
                        HYD_DIAG_CODE_INTERNAL_ERROR,
                        timestamp,
                        NULL,
                        &fb->STATE.references);
        return false;
    }

    if (!HYD_MotionUtils_AxisRefIsValid(&fb->AXIS_REF)) {
        HYD_StateReporter_ReportFault(fb,
                        HYD_DIAG_CODE_SENSOR_FAULT,
                        fb->AXIS_REF.timestamp,
                        &fb->_activeSegment,
                        &fb->STATE.references);
        return false;
    }

    if (!HYD_UseSimulationFixedStep(fb) &&
        fb->_lastFeedbackTimestamp >= 0.0 &&
        fb->AXIS_REF.timestamp < fb->_lastFeedbackTimestamp) {
        HYD_StateReporter_ReportFault(fb,
                        HYD_DIAG_CODE_TIMESTAMP_ROLLBACK,
                        fb->AXIS_REF.timestamp,
                        &fb->_activeSegment,
                        &fb->STATE.references);
        return false;
    }

    if (HYD_UseSimulationFixedStep(fb)) {
        holdDuration = HYD_GetSimulationTickElapsed(fb, fb->_simHoldStartTick);
        if (fb->_simTick > fb->_simHoldStartTick) {
            fb->_simSegmentStartTick += (fb->_simTick - fb->_simHoldStartTick);
        }
        fb->_simHoldStartTick = 0U;
    } else {
        holdDuration = timestamp - fb->_holdStateTime;
        if (holdDuration < 0.0) {
            holdDuration = 0.0;
        }
        fb->_segmentStartTime += holdDuration;
    }

    fb->_holdStateTime = 0.0;
    fb->SEGMENT_COMPLETED = false;
    HYD_PressureFlowStepState history = fb->_pressureController.flowStep;
    HYD_BOOL resumeStep = history.active && history.target == fb->_activeSegment.targetPressure &&
        fb->_directOwnerKind == HYD_DIRECT_CMD_PRESSURE_HANDLE && HYD_MotionControlFB_GetDirectCommandId(fb);
    if (!HYD_PrimeSegmentControllers(fb, &fb->_activeSegment, timestamp, !resumeStep)) {
        return false;
    }
    if (resumeStep) {
        /* Hold applied zero. Neither stale flow feedback nor the pre-Hold
         * command may seed this target's first request after re-priming. */
        HYD_PressureFlowStepState* step = &fb->_pressureController.flowStep;
        fb->_lastCommandedFlow = fb->_pressureController.previousOutput = 0.0f;
        fb->_pressureController.trackingRequested = false;
        step->valid = step->active = step->reconnect = true;
        step->sawPush = history.sawPush;
        step->target = history.target;
        step->rawCap = fb->_activeSegment.maxFlow;
        step->hardCap = step->admitted = HYD_ResolvePressureOutputMax(fb, &fb->_activeSegment);
        step->recoveries = history.recoveries;
        step->recoveryScans = history.recoveryScans;
        step->reached = history.reached;
        step->settled = history.settled;
        step->exhausted = history.exhausted;
    }
    HYD_StateReporter_SetSegmentTag(fb, fb->_activeSegment.segmentTag);
    HYD_StateReporter_SetSegmentSource(fb, fb->_activeSegmentSource);
    HYD_StateReporter_SetActive(fb, true);
    HYD_StateReporter_SetFinished(fb, false);
    HYD_StateReporter_SetFault(fb, false);
    HYD_StateReporter_SetStatus(fb, HYD_STATUS_RUNNING);
    HYD_StateReporter_SetPlannedDirection(fb, fb->_activeSegment.direction);
    HYD_StateReporter_SetFbState(fb, HYD_FB_STATE_STARTING);
    return true;
}

static void HYD_AbortNow(HYD_MotionControlFB* fb,
                         HYD_TIME timestamp) {
    if (fb == NULL) {
        return;
    }

    HYD_ClearStartCommandInput(fb);
    HYD_SafetyStateManager_ApplyIdleState(fb, true, false);
    /* Ensure outputs are forced to a safe state immediately on abort */
    HYD_StateReporter_ApplySafeOutputs(fb);
    fb->_holdStateTime = 0.0;
    fb->_lastCommandedFlow = 0.0;
    /* Abort ends any pending Stop; a takeover must not inherit its ramp. */
    fb->_isStopping = false;
    fb->_stopStartTime = 0.0;
    fb->_simStopStartTick = 0U;
    fb->_stopStartVel = 0.0;
    fb->_stopDeceleration = 0.0;
    fb->_stopRampLatched = false;
    fb->_stopRampSeconds = 0.0f;
    HYD_ResetReadyContextPreview(fb);
    HYD_StateReporter_ClearSegmentTag(fb);
    HYD_StateReporter_SetSegmentSource(fb, HYD_SEGMENT_SOURCE_NONE);
    fb->_directSessionState = HYD_DIRECT_SESSION_ABORTED;
    fb->_directOwnerKind = HYD_DIRECT_CMD_NONE;
    fb->_directOwnerTicket = 0U;
    HYD_ClearContinuousAbsoluteContext(&fb->_directContinuousAbsolute);
    HYD_ClearDirectPendingSlot(fb);
    HYD_StateReporter_SetFbState(fb, HYD_FB_STATE_ABORTED);
    HYD_StateReporter_ReportDiagnostic(fb,
                                       HYD_DIAG_CODE_ABORTED,
                                       HYD_DIAG_SEVERITY_INFO,
                                       timestamp,
                                       NULL,
                                       &fb->STATE.references);
    HYD_AdvanceExecutionId(fb);
    /* External ABORT terminates the current recipe batch — bump
     * _recipeBatchId so the IEC adapter detects ownership loss on any
     * outer MoveProfile FB. */
    fb->_recipeBatchId++;
}

static void HYD_MaintainNonExecutingState(HYD_MotionControlFB* fb,
                                          HYD_BOOL autoClearLiveDiagnostic) {
    HYD_FbState preservedState;

    if (fb == NULL) {
        return;
    }

    if (fb->STATE.finished) {
        preservedState = fb->FB_STATE;
        HYD_SafetyStateManager_ApplyIdleState(fb, true, fb->SEGMENT_COMPLETED);
        if (preservedState == HYD_FB_STATE_ABORTED) {
            HYD_StateReporter_SetFbState(fb, HYD_FB_STATE_ABORTED);
        }
        if (autoClearLiveDiagnostic) {
            HYD_StateReporter_ClearLiveDiagnosticInNonFaultHold(fb);
        }
        return;
    }

    if (fb->SEGMENT_COMPLETED) {
        HYD_SafetyStateManager_ApplyIdleState(fb, false, true);
        if (autoClearLiveDiagnostic) {
            HYD_StateReporter_ClearLiveDiagnosticInNonFaultHold(fb);
        }
        return;
    }

    HYD_SafetyStateManager_ApplyIdleState(fb, false, false);
    HYD_ResetReadyContextPreview(fb);
    if (autoClearLiveDiagnostic) {
        HYD_StateReporter_ClearLiveDiagnosticInNonFaultHold(fb);
    }
}

static void HYD_MaintainPausedHoldState(HYD_MotionControlFB* fb,
                                        HYD_BOOL autoClearLiveDiagnostic) {
    if (fb == NULL) {
        return;
    }

    if (!fb->_activeSegmentValid) {
        HYD_StateReporter_ReportFault(fb,
                        HYD_DIAG_CODE_INTERNAL_ERROR,
                        fb->AXIS_REF.timestamp,
                        NULL,
                        &fb->STATE.references);
        return;
    }

    HYD_StateReporter_SetSegmentTag(fb, fb->_activeSegment.segmentTag);
    HYD_StateReporter_SetSegmentSource(fb, fb->_activeSegmentSource);
    HYD_StateReporter_SetHoldState(fb);
    if (autoClearLiveDiagnostic) {
        HYD_StateReporter_ClearLiveDiagnosticInNonFaultHold(fb);
    }
}

static HYD_BOOL HYD_MotionControlFB_ConsumePendingCommand(HYD_MotionControlFB* fb,
                                                          HYD_FbCommand* processedCommand) {
    HYD_FbCommand command;
    HYD_UINT segmentIndex;
    HYD_TIME timestamp;
    HYD_FbState effectiveState;
    HYD_BOOL ctxValid;
    HYD_REAL ctxCrossing;

    if (processedCommand != NULL) {
        *processedCommand = HYD_CMD_NONE;
    }

    if (fb == NULL || fb->_pendingCommand == HYD_CMD_NONE) {
        return true;
    }

    command = fb->_pendingCommand;
    segmentIndex = fb->_pendingCommandSegmentIndex;
    timestamp = fb->_pendingCommandTimestamp;
    HYD_ClearPendingCommand(fb);

    if (processedCommand != NULL) {
        *processedCommand = command;
    }

    effectiveState = HYD_MotionValidator_ResolveEffectiveFbState(fb);
    if (!HYD_IsCommandAllowedInState(command, effectiveState)) {
        if (effectiveState != HYD_FB_STATE_FAULT) {
            HYD_ReportCommandNotAllowed(fb,
                                        command,
                                        effectiveState,
                                        timestamp,
                                        segmentIndex,
                                        &fb->STATE.references);
        }
        return true;
    }

    switch (command) {
        case HYD_CMD_START:
            /* Initial Start opens a fresh recipe batch (or a fresh direct
             * session). Bump _recipeBatchId so a re-issued MoveProfile after
             * Reset / Done observes a distinct batch identity from the
             * previous run. NextSegment (HYD_CMD_NEXT) deliberately does
             * NOT bump _recipeBatchId — multi-segment recipe progress must
             * not look like external takeover. */
            fb->_recipeBatchId++;
            return HYD_BeginSegment(fb, segmentIndex, timestamp, NULL);
        case HYD_CMD_NEXT:
            (void)HYD_AdvanceToNextSegment(fb, timestamp);
            return true;
        case HYD_CMD_STOP:
            if (fb->_activeSegmentSource == HYD_SEGMENT_SOURCE_DIRECT) {
                HYD_RecordPreemptedDirectTicket(fb,
                                                fb->_directOwnerTicket,
                                                fb->_directOwnerKind);
            }
            HYD_AdvanceExecutionId(fb);
            /* STOP preempts any active recipe segment — bump
             * _recipeBatchId so the outer MoveProfile observes ownership
             * loss even though _activeSegmentSource stays RECIPE. */
            fb->_recipeBatchId++;
            fb->_directOwnerTicket = (uint16_t)fb->_executionId;
            fb->_directOwnerKind = HYD_DIRECT_CMD_STOP;
            /* Read before the clear: the Stop latch bounds the ramp by this end velocity. */
            ctxValid = fb->_directContinuousAbsolute.valid;
            ctxCrossing = fb->_directContinuousAbsolute.crossingVelocity;
            HYD_ClearContinuousAbsoluteContext(&fb->_directContinuousAbsolute);
            fb->_directSessionState = HYD_DIRECT_SESSION_STOPPING;
            fb->_isStopping = true;
            fb->_stopStartTime = timestamp;
            fb->_simStopStartTick = fb->_simTick;
            if (fb->_activeSegment.mode == HYD_MODE_POSITION ||
                fb->_activeSegment.mode == HYD_MODE_SPEED_RAMP) {
                fb->_stopStartVel = fb->STATE.plannedVelocity;
            } else {
                fb->_stopStartVel = fb->AXIS_REF.velocity;
                if (fabs(fb->_stopStartVel) < 0.001f) {
                    fb->_stopStartVel = fb->STATE.plannedVelocity;
                }
            }
            HYD_LatchStopRamp(fb, ctxValid, ctxCrossing);
            return true;
        case HYD_CMD_HOLD:
            HYD_EnterHoldNow(fb, timestamp);
            return false;
        case HYD_CMD_RESUME:
            return HYD_ResumeHeldSegment(fb, timestamp);
        case HYD_CMD_ABORT:
            /* C-3: clear faultActive so FAULT->ABORTED transition is clean.
             * Diagnostic retention is preserved (LAST_FAULT_SNAPSHOT + history). */
            if (fb->STATE.faultActive) {
                fb->STATE.faultActive = false;
            }
            HYD_AbortNow(fb, timestamp);
            return false;
        default:
            return true;
    }
}

static void HYD_MotionControlFB_RunStateMachine(HYD_MotionControlFB* fb,
                                                HYD_BOOL allowRunningExecution) {
    if (fb == NULL || !allowRunningExecution) {
        return;
    }

    switch (fb->FB_STATE) {
        case HYD_FB_STATE_STARTING:
        case HYD_FB_STATE_RUNNING:
            HYD_MotionControlFB_RunRunningState(fb);
            break;
        case HYD_FB_STATE_DISABLED:
        case HYD_FB_STATE_IDLE:
        case HYD_FB_STATE_READY:
        case HYD_FB_STATE_SEGMENT_COMPLETE:
        case HYD_FB_STATE_HOLD:
        case HYD_FB_STATE_DONE:
        case HYD_FB_STATE_ABORTED:
        case HYD_FB_STATE_FAULT:
        default:
            break;
    }
}

static void HYD_MotionControlFB_PublishOutputs(HYD_MotionControlFB* fb,
                                                HYD_BOOL autoClearLiveDiagnostic) {
    if (fb == NULL) {
        return;
    }

    if (fb->STATE.faultActive) {
        HYD_SafetyStateManager_ApplyFaultHold(fb);
        fb->SEGMENT_CHANGED = fb->_segmentChangedFlag;
        fb->_segmentChangedFlag = false;
        return;
    }

    switch (fb->FB_STATE) {
        case HYD_FB_STATE_STARTING:
        case HYD_FB_STATE_RUNNING:
            break;
        case HYD_FB_STATE_HOLD:
            HYD_MaintainPausedHoldState(fb, autoClearLiveDiagnostic);
            break;
        case HYD_FB_STATE_DISABLED:
        case HYD_FB_STATE_IDLE:
        case HYD_FB_STATE_READY:
        case HYD_FB_STATE_SEGMENT_COMPLETE:
        case HYD_FB_STATE_DONE:
        case HYD_FB_STATE_ABORTED:
        case HYD_FB_STATE_FAULT:
        default:
            HYD_MaintainNonExecutingState(fb, autoClearLiveDiagnostic);
            break;
    }

    fb->SEGMENT_CHANGED = fb->_segmentChangedFlag;
        fb->_segmentChangedFlag = false;
}

/*
 * Configure a single HYD_DiagnosticCriteria from segment tolerances.
 * Called once per segment start (HYD_BeginSegment), not every cycle.
 * This preserves debounce/hysteresis/fault-escalation state across cycles
 * while keeping the criteria configuration stable for the segment lifetime.
 */
static void HYD_ConfigureSegmentCriteria(HYD_DiagnosticCriteria* criteria,
                                          HYD_REAL baseThreshold,
                                          HYD_DiagnosticCode code,
                                          HYD_ProtectionAction action) {
    if (criteria == NULL) {
        return;
    }

    /* Preserve existing suppress/escalation/debounce/hysteresis defaults that
     * were set by CreateDefaultXxxCriteria during Init. Only override the
     * fields that must adapt to the current segment's tolerances. */
    criteria->baseThreshold = baseThreshold;
    criteria->diagnosticCode = code;
    criteria->severity = HYD_DIAG_SEVERITY_WARNING;
    criteria->protectionAction = action;
}

static void HYD_UpdateMonitorPositionError(HYD_ErrorMonitor* monitor,
                                           const HYD_MotionSegment* segment,
                                           const HYD_AxisRef* axisRef,
                                           HYD_TIME currentTime) {
    HYD_BOOL wasActive;
    HYD_REAL positionTolerance;

    if (monitor == NULL || segment == NULL || axisRef == NULL) {
        return;
    }

    positionTolerance = HYD_Segment_GetPositionTolerance(segment);
    wasActive = monitor->positionErrorActive;
    monitor->positionError = segment->targetPosition - axisRef->position;

    /* Position error is "active" only when it exceeds the configured tolerance.
     * Comparing against zero would make positionErrorActive almost always true
     * due to floating-point representation, causing false duration accumulation. */
    monitor->positionErrorActive =
        (positionTolerance > 0.0 && fabs(monitor->positionError) > positionTolerance) ? true : false;

    if (!monitor->positionErrorActive) {
        monitor->positionErrorDuration = 0.0;
        return;
    }

    if (!wasActive) {
        monitor->positionErrorStartTime = currentTime;
        monitor->positionErrorDuration = 0.0;
        return;
    }

    monitor->positionErrorDuration = currentTime - monitor->positionErrorStartTime;
}

/* Reverse relief flow offered to the pressure controller (L/min, <= 0).
 * Parameter 42 sets the reverse pump speed in rpm; 0 keeps
 * HYD_PRESSURE_RELIEF_SPEED_RATIO of the pump speed limit. The pressure
 * controller still bounds it by the pump reverse capability. */
static HYD_REAL HYD_GetPressureReliefFlow(const HYD_MotionControlFB* fb) {
    HYD_REAL gain;

    if (fb->_params.pressureReliefSpeedRpm > 0.0f) {
        HYD_MotionControlFB_GetEffectivePumpConfig(fb, &gain, NULL);
        return (gain > 0.0f) ? -fb->_params.pressureReliefSpeedRpm / gain : 0.0f;
    }
    return -HYD_GetPumpFlowLimit(fb) * HYD_PRESSURE_RELIEF_SPEED_RATIO;
}

/* Profiled pressure reference (spec 2026-11-23 §4.2/§4.3): pressure segments
 * with a configured Kq (parameter 37) and a non-RBF strategy only. */
static HYD_BOOL HYD_ResolvePressureProfileLimits(const HYD_MotionControlFB* fb,
                                                 const HYD_MotionSegment* segment,
                                                 HYD_REAL pressureOutputMax,
                                                 HYD_RampProfileLimits* limits) {
    HYD_REAL gain;

    if (segment->mode != HYD_MODE_PRESSURE_CLOSED_LOOP ||
        !(fb->_params.kqBarPerSecRpm > 0.0f) ||
        segment->pressureController == HYD_PRESSURE_CONTROLLER_RBF_PID ||
        segment->pressureController == HYD_PRESSURE_CONTROLLER_RBF_PI) {
        return false;
    }
    HYD_MotionControlFB_GetEffectivePumpConfig(fb, &gain, NULL);
    if (!HYD_PressureController_ResolveRateLimits(fb->_params.kqBarPerSecRpm,
                                                  fb->_params.ksysBarPerRpm,
                                                  gain,
                                                  segment->targetPressure,
                                                  pressureOutputMax,
                                                  HYD_GetPressureReliefFlow(fb),
                                                  &limits->riseRate,
                                                  &limits->fallRate)) {
        return false;
    }
    limits->brakeTime = (fb->_params.pressureBrakeTimeMs > 0.0f)
        ? fb->_params.pressureBrakeTimeMs * 0.001f
        : HYD_THRESH_PRESSURE_PROFILE_BRAKE_TIME_S;
    return true;
}

/* Pressure push/handover decision for this scan (spec 2026-12-05 §4.1),
 * taken before the reference step. Non-pressure segments never push. */
static void HYD_ResolvePressurePush(HYD_MotionControlFB* fb,
                                    const HYD_MotionSegment* segment,
                                    HYD_BOOL profiled,
                                    HYD_PressurePushOutput* push) {
    HYD_PressurePushInput input;

    memset(push, 0, sizeof(*push));
    if (segment->mode != HYD_MODE_PRESSURE_CLOSED_LOOP) {
        return;
    }
    memset(&input, 0, sizeof(input));
    input.targetPressure = segment->targetPressure;
    input.measuredPressure = fb->AXIS_REF.pressure;
    input.referencePressure = fb->_rampController.rampedPressure;
    input.minTargetPressure = fb->_params.pressurePushMinBar;
    input.targetRaised = !fb->_rampController.profileLatched ||
                         segment->targetPressure > fb->_rampController.transitionTargetPressure;
    input.allowed = profiled;
    HYD_PressureController_UpdatePush(&fb->_pressureController, &input, push);
}

static HYD_BOOL HYD_ExecuteActiveSegmentControl(HYD_MotionControlFB* fb,
                                                const HYD_MotionSegment* segment,
                                                HYD_REAL elapsed,
                                                HYD_REAL deltaTime,
                                                HYD_REAL pressureOutputMax,
                                                HYD_REAL flowRisePerScan,
                                                HYD_RampControllerOutput* rampOutput,
                                                HYD_MotionPlannerOutput* plannerOutput,
                                                HYD_PressureControllerOutput* pressureOutput,
                                                HYD_PumpConverterOutput* pumpOutput,
                                                HYD_ExecutionReference* executionReference) {
    HYD_RampControllerInput rampInput;
    HYD_RampProfileLimits profileLimits;
    HYD_MotionPlannerInput plannerInput;
    HYD_PressureControllerInput pressureInput;
    HYD_PumpConverterInput pumpInput;
    HYD_VelocityControllerInput velocityInput;
    HYD_VelocityControllerOutput velocityOutput;
    HYD_ActuationMapperOutput mapped;
    HYD_DiagnosticCode mappingCode;
    HYD_MotionBlendContext localContinuousBlend;
    const HYD_MotionBlendContext* selectedBlend = fb->_directBlendContext.active
        ? &fb->_directBlendContext
        : NULL;

    if (fb == NULL || segment == NULL || rampOutput == NULL || plannerOutput == NULL ||
        pressureOutput == NULL || pumpOutput == NULL || executionReference == NULL) {
        return false;
    }

    memset(rampOutput, 0, sizeof(*rampOutput));
    memset(plannerOutput, 0, sizeof(*plannerOutput));
    memset(pressureOutput, 0, sizeof(*pressureOutput));
    memset(pumpOutput, 0, sizeof(*pumpOutput));
    memset(executionReference, 0, sizeof(*executionReference));
    fb->STATE.limitFlags = 0u;

    /* A stopped pressure segment has no velocity or pressure setpoint.
     * Leave its pump request at zero while protection and Stop keep scanning. */
    if (fb->_isStopping && segment->mode == HYD_MODE_PRESSURE_CLOSED_LOOP) {
        memset(&fb->_pressureController.flowStep, 0, sizeof(fb->_pressureController.flowStep));
        plannerOutput->direction = HYD_DIRECTION_HOLD;
        pressureOutput->appliedStrategy = HYD_PRESSURE_CONTROLLER_NONE;
        executionReference->elapsedTime = elapsed;
        fb->_plannerState.lastTargetVelocity = 0.0f;
        fb->STATE.actuatorDirection = HYD_DIRECTION_HOLD;
#if HYD_ENABLE_MECHANISM_TELEMETRY
        fb->STATE.actuatorVelocityCommand = 0.0f;
#endif
#if HYD_ENABLE_FLOW_DIAGNOSTIC_TELEMETRY
        fb->STATE.requestedFlow = 0.0f;
#endif
        return true;
    }

    {
        HYD_TIME controllerTime = HYD_GetCurrentSegmentTime(fb);
        HYD_BOOL profiled;
        HYD_PressurePushOutput push;

        /* Leaving a zero target (CONTINUOUSUPDATE 0 -> T): start the new
         * reference at the measured pressure, not at the old reference left
         * near 0 below the residual pressure. A target below the pressure
         * continues the release at the profile fall-rate bound. */
        if (segment->mode == HYD_MODE_PRESSURE_CLOSED_LOOP &&
            !(segment->targetPressure < HYD_THRESH_PRESSURE_ZERO_TARGET_BAR) &&
            HYD_PressureController_IsZeroTargetActive(&fb->_pressureController)) {
            HYD_RampController_Init(&fb->_rampController, fb->AXIS_REF.pressure,
                                    fb->_rampController.lastTimestamp);
            if (segment->targetPressure < fb->AXIS_REF.pressure &&
                HYD_ResolvePressureProfileLimits(fb, segment, pressureOutputMax, &profileLimits)) {
                fb->_rampController.profileRate = -profileLimits.fallRate;
            }
        }

        rampInput.targetPressure = segment->targetPressure;
        rampInput.rampRate = segment->pressureRampRate;
        rampInput.currentTime = controllerTime;
        profiled = HYD_ResolvePressureProfileLimits(fb, segment, pressureOutputMax, &profileLimits);
        if (segment->mode == HYD_MODE_PRESSURE_CLOSED_LOOP) {
            HYD_BOOL eligible = flowRisePerScan > 0.0f && profiled &&
                segment->pressureController == HYD_PRESSURE_CONTROLLER_PI &&
                segment->endCondition == HYD_END_MANUAL && segment->direction == HYD_DIRECTION_HOLD &&
                fb->_activeSegmentSource == HYD_SEGMENT_SOURCE_DIRECT &&
                fb->_directOwnerKind == HYD_DIRECT_CMD_PRESSURE_HANDLE && fb->_directOwnerTicket != 0U &&
                fb->_params.pressurePushMinBar > 0.0f &&
                segment->targetPressure >= fb->_params.pressurePushMinBar;

            memset(&pressureInput, 0, sizeof(pressureInput));
            HYD_MotionControlFB_GetEffectivePumpConfig(fb, &pressureInput.flowToPumpSpeedGain,
                                                       &pressureInput.pumpSpeedLimit);
            pressureInput.flowRisePerScan = flowRisePerScan;
            pressureInput.outputMax = HYD_PressureController_PrepareFlowStep(
                &fb->_pressureController, segment->targetPressure, segment->maxFlow, pressureOutputMax,
                fb->_lastCommandedFlow, flowRisePerScan, eligible);
        }
        HYD_ResolvePressurePush(fb, segment, profiled, &push);
        if (profiled && push.action == HYD_PRESSURE_PUSH_ACTIVE) {
            /* Push: the reference sits on the measured pressure. */
            HYD_RampController_TrackProfiled(&fb->_rampController, &rampInput, &profileLimits,
                                             push.seedPressure, push.seedRate, rampOutput);
        } else if (profiled) {
            HYD_TIME rampDt = HYD_UseSimulationFixedStep(fb)
                ? deltaTime
                : controllerTime - fb->_rampController.lastTimestamp;
            if (push.action == HYD_PRESSURE_PUSH_HANDOVER) {
                HYD_RampController_HandoverProfiled(&fb->_rampController, &rampInput,
                                                    &profileLimits, push.seedPressure,
                                                    push.seedRate,
                                                    HYD_THRESH_PRESSURE_PUSH_BRAKE_DECEL);
            }
            HYD_REAL liveRiseRate = 0.0f;
            HYD_RampProfileLimits liveLimits;
            if (fb->_pressureController.flowStep.active && pressureInput.outputMax < pressureOutputMax &&
                HYD_ResolvePressureProfileLimits(fb, segment, pressureInput.outputMax, &liveLimits)) {
                liveRiseRate = liveLimits.riseRate;
            }
            HYD_RampController_ExecuteProfiledCappedWithDt(&fb->_rampController, &rampInput,
                &profileLimits, rampDt, liveRiseRate, rampOutput);
        } else if (HYD_UseSimulationFixedStep(fb)) {
            HYD_RampController_ExecuteWithDt(&fb->_rampController, &rampInput, deltaTime, rampOutput);
        } else {
            HYD_RampController_Execute(&fb->_rampController, &rampInput, rampOutput);
        }
    }

    plannerOutput->direction = HYD_DIRECTION_HOLD;
    pressureOutput->appliedStrategy = HYD_PRESSURE_CONTROLLER_NONE;

    if (segment->mode == HYD_MODE_PRESSURE_CLOSED_LOOP) {
        HYD_REAL pumpFlowLimit;

        pumpFlowLimit = HYD_GetPumpFlowLimit(fb);
        pressureInput.targetPressure = rampOutput->rampedPressure;
        pressureInput.measuredPressure = fb->AXIS_REF.pressure;
        /* The pressure controller owns the reverse-flow policy.  Expose the
         * complete configured pump capability; the controller will set this
         * to zero when reverse relief is not currently allowed. */
        pressureInput.outputMin = HYD_GetPressureReliefFlow(fb);
        /* Feedforward is a nominal holding flow: the leak at the reference
         * with ksys (parameter 34), otherwise an empirical share of the
         * segment flow. It must not bypass the active process/pump cap. */
        pressureInput.feedforwardFlow = (fb->_params.ksysBarPerRpm > 0.0f)
            ? HYD_ClampReal(HYD_PressureController_HoldFlow(rampOutput->rampedPressure,
                                                            fb->_params.ksysBarPerRpm,
                                                            pressureInput.flowToPumpSpeedGain),
                            0.0f, pressureInput.outputMax)
            : HYD_ClampReal(segment->targetFlow, 0.0f, pressureInput.outputMax) *
                  HYD_PRESSURE_LEGACY_FF_FLOW_RATIO;
        pressureInput.systemGainBarPerRpm = fb->_params.ksysBarPerRpm;
        HYD_MotionControl_GetPumpFeedback(&pressureInput.pumpFeedback);
        pressureInput.targetPressureRate = rampOutput->rampedPressureRate;
        pressureInput.kqBarPerSecRpm = fb->_params.kqBarPerSecRpm;
        pressureInput.pumpRippleOrder = (HYD_UINT8)fb->_params.pumpRippleOrder;
        pressureInput.rippleComp = &fb->_pressureRippleComp;
        /* Parameter 44 is also the low/high-pressure boundary of the motion feed. */
        pressureInput.motionFeedMaxTarget = fb->_params.pressurePushMinBar;
        pressureInput.motionFeedMinVelocity = fb->_params.pressureMotionMinVel;
        pressureInput.drivenVelocity = HYD_GetDrivenVelocity(fb);
        pressureInput.timestamp = HYD_GetCurrentSegmentTime(fb);
        HYD_PressureController_Execute(segment,
                                       &fb->_pressureController,
                                       &pressureInput,
                                       pressureOutput);
        plannerOutput->targetFlow = pressureOutput->outputFlow;
        plannerOutput->direction = segment->direction;
        if (pressureOutput->unsaturatedOutputFlow > segment->maxFlow ||
            pressureInput.outputMax < segment->maxFlow) {
            fb->STATE.limitFlags |= HYD_LIMIT_FLAG_FLOW;
        }
        if (pumpFlowLimit > 0.0f &&
            pressureOutput->unsaturatedOutputFlow > pumpFlowLimit) {
            fb->STATE.limitFlags |= HYD_LIMIT_FLAG_PUMP_SPEED;
        }
    } else {
        memset(&plannerInput, 0, sizeof(plannerInput));
        memset(&localContinuousBlend, 0, sizeof(localContinuousBlend));
        if (fb->_directOwnerKind == HYD_DIRECT_CMD_MOVE_CONTINUOUS_ABSOLUTE &&
            fb->_directContinuousAbsolute.valid &&
            (fb->_directContinuousAbsolute.phase == HYD_CONTABS_PHASE_APPROACH ||
             (fb->_directContinuousAbsolute.phase == HYD_CONTABS_PHASE_STOPPING &&
              fabs(fb->_directContinuousAbsolute.sustainVelocity) <=
                  HYD_THRESH_DECEL_TARGET_VEL_DONE))) {
            localContinuousBlend.active = true;
            localContinuousBlend.bufferMode = HYD_BUFFER_MODE_BLENDING_NEXT;
            localContinuousBlend.blendVelocity = fb->_directContinuousAbsolute.crossingVelocity;
            localContinuousBlend.switchPosition = fb->_directContinuousAbsolute.targetPosition;
            localContinuousBlend.switchTolerance = HYD_Segment_GetPositionTolerance(segment);
            selectedBlend = &localContinuousBlend;
        }
        plannerInput.axisRef = &fb->AXIS_REF;
        plannerInput.segment = segment;
        plannerInput.elapsedTime = elapsed;
        plannerInput.deltaTime = (deltaTime > 0.0) ? deltaTime : 0.0;
        plannerInput.rampedPressure = rampOutput->rampedPressure;
        if (fb->_isDecelerating) {
            plannerInput.decelElapsed = HYD_GetDecelerationElapsedTime(fb);
            plannerInput.decelStartVel = fb->_decelStartVel;
        } else {
            plannerInput.decelElapsed = 0.0;
            plannerInput.decelStartVel = 0.0;
        }
        plannerInput.state = &fb->_plannerState;
        plannerInput.blend = selectedBlend;
        plannerInput.lastActiveDirection = fb->_lastActiveDirection;
        /* Dead time is not a transition time: no 100 ms minimum applies. */
        plannerInput.responseDelay = fb->_params.responseDelayMs * 0.001f;
        HYD_REAL plannedMagnitudeBefore = fabs(fb->_plannerState.lastTargetVelocity);
        /* 规划器执行时会用不含速比的油缸增益改写 lastTargetFlow，须在执行前取上一拍映射流量 */
        HYD_REAL mappedFlowBefore = fabs(fb->_plannerState.lastTargetFlow);
        HYD_MotionPlanner_Execute(&plannerInput, plannerOutput);

        /* D2：刹距可行性诊断。判定对象是规划器本周期锚定的、指向终点速度的
         * 减速斜坡；所需距离超过剩余行程即说明恒时间减速已不可行，由包络兜底
         * 并上报 WARNING。不改变规划输出；反应归流程层。
         * 参考速率分级（评审裁定）：blend 终点停车（vt<=0）经二次触发+包络
         * 落地，其有效减速速率就是包络速率 a_env，释放上冲后重锚出的小速率
         * 不是短缺；其余场景用规划器本周期锚定的斜坡速率。 */
        if (segment->mode == HYD_MODE_POSITION &&
            segment->endCondition == HYD_END_POSITION &&
            (plannerOutput->direction == HYD_DIRECTION_EXTEND ||
             plannerOutput->direction == HYD_DIRECTION_RETRACT)) {
            HYD_REAL terminalVelocity = 0.0f;
            HYD_REAL switchPosition = segment->targetPosition;
            HYD_REAL rampRate = fabs(fb->_plannerState.transitionRate);
            HYD_REAL rampTarget = fabs(fb->_plannerState.transitionTargetVelocity);
            HYD_REAL envelopeRate = HYD_ResolveSegmentBrakingAccelerationForBlend(segment);
            HYD_REAL jitterDt = (isfinite(plannerInput.deltaTime) &&
                                 plannerInput.deltaTime > 0.0f)
                ? plannerInput.deltaTime : 0.0f;
            HYD_REAL remaining;

            if (selectedBlend != NULL && selectedBlend->active) {
                terminalVelocity = HYD_ClampReal(selectedBlend->blendVelocity,
                                                 0.0f, segment->maxVelocity);
                switchPosition = selectedBlend->switchPosition;
                if (terminalVelocity <= 0.0f) {
                    rampRate = envelopeRate;
                }
            }
            remaining = (plannerOutput->direction == HYD_DIRECTION_EXTEND)
                ? (switchPosition - fb->AXIS_REF.position)
                : (fb->AXIS_REF.position - switchPosition);
            /* 抖动带跳过（评审裁定）：末端速度差在一个包络步长 a_env*dt 内
             * 的抖动不是短缺；其余判定按简报。
             * 响应延迟预留（裁定延伸）：blend 走零延迟包络（Task 2），不像
             * 非 blend 包络那样在判别式里预留 (a·τ)² 项；一拍执行滞后下，
             * 名义包络末端的所需距离会比剩余行程多出每拍速度衰减×dt
             * （包络动力学下每拍衰减 ≤ 2·a_env·dt，即残留 ≤ 2·a_env·dt²）。
             * 该项补齐等效预留，消除末端 µm 级滞后残留误报；A/B 类短缺为
             * mm 级差距，不受影响。 */
            if (remaining > 0.0f &&
                plannedMagnitudeBefore > terminalVelocity &&
                (plannedMagnitudeBefore - terminalVelocity) >
                    envelopeRate * jitterDt &&
                rampRate > 0.0f &&
                fabs(rampTarget - terminalVelocity) <=
                    0.01f + 0.001f * terminalVelocity &&
                (plannedMagnitudeBefore * plannedMagnitudeBefore -
                 terminalVelocity * terminalVelocity) / (2.0f * rampRate) >
                    remaining +
                    plannedMagnitudeBefore * plannerInput.deltaTime +
                    2.0f * envelopeRate * jitterDt * jitterDt +
                    HYD_Segment_GetPositionTolerance(segment)) {
                fb->STATE.limitFlags |= HYD_LIMIT_FLAG_BRAKING_DISTANCE;
            }
        }

        {
            HYD_REAL velocityFlowLimit = segment->maxFlow;
            HYD_REAL pumpFlowLimit = HYD_GetPumpFlowLimit(fb);
            HYD_REAL hardwareFlowLimit;
            HYD_BOOL flowPercentActive =
                fb->_directOwnerKind == HYD_DIRECT_CMD_MOVE_CONTINUOUS_ABSOLUTE &&
                fb->_directContinuousAbsolute.valid &&
                fb->_directContinuousAbsolute.flowPercent > 0.0f;
            HYD_REAL percentFlowCap = 0.0f;
            if (segment->targetFlow > 0.0f &&
                segment->targetFlow < velocityFlowLimit) {
                velocityFlowLimit = segment->targetFlow;
            }
            if (pumpFlowLimit > 0.0f &&
                (velocityFlowLimit <= 0.0f || pumpFlowLimit < velocityFlowLimit)) {
                velocityFlowLimit = pumpFlowLimit;
            }
            hardwareFlowLimit = velocityFlowLimit;
            if (flowPercentActive) {
                /* spec §4.3.3：q_cap = clamp(q_target, q_prev ∓ rate·dt)。 */
                HYD_REAL flowBase = HYD_ResolveFlowPercentBase(fb);
                HYD_REAL qTarget = fb->_directContinuousAbsolute.flowPercent * 0.01f *
                                   flowBase;
                HYD_REAL qPrev = mappedFlowBefore;
                HYD_REAL step = fb->_directContinuousAbsolute.flowRampRate *
                                plannerInput.deltaTime;

                percentFlowCap = HYD_ClampReal(qTarget, qPrev - step, qPrev + step);
                if (fabs(qPrev - qTarget) <= step) {
                    /* 过渡完成（上限已到目标）：本段余下的恢复速率改为 Q_base / t_acc，
                     * 规划器短暂下探后不再按很小的过渡速率爬回（终审 I1）。只换速率，
                     * 上限仍以 q_prev 为中心限幅、不超过 q_target。 */
                    fb->_directContinuousAbsolute.flowRampRate =
                        flowBase / HYD_MotionTimeMsToSeconds(segment->maxAcceleration);
                }
                if (!(percentFlowCap > 0.0f)) {
                    /* 映射层把 maxFlow = 0 当作不限流 */
                    percentFlowCap = HYD_REAL_EPSILON;
                }
                if (velocityFlowLimit <= 0.0f || percentFlowCap < velocityFlowLimit) {
                    velocityFlowLimit = percentFlowCap;
                }
            }
            if (HYD_MotionControlFB_MapTemplateVelocity(
                    fb, segment, plannerOutput->targetVelocity,
                    velocityFlowLimit, &mapped, &mappingCode)) {
                if (flowPercentActive && mapped.flowLimitActive) {
                    /* spec §4.3.4：规划速度回算为本周期可实现速度，刹车距离按真实速度计算 */
                    HYD_REAL sign = (plannerOutput->targetVelocity < 0.0f) ? -1.0f : 1.0f;
                    plannerOutput->targetVelocity = sign * mapped.maxTemplateVelocity;
                    fb->_plannerState.lastTargetVelocity = plannerOutput->targetVelocity;
                }
                plannerOutput->targetFlow = mapped.requestedFlow;
                fb->_plannerState.lastTargetFlow = mapped.requestedFlow;
#if HYD_ENABLE_FLOW_DIAGNOSTIC_TELEMETRY
                fb->STATE.requestedFlow = mapped.unlimitedRequestedFlow;
                fb->STATE.effectiveCylinderGain = mapped.effectiveCylinderGain;
                fb->STATE.maxTemplateVelocity = mapped.maxTemplateVelocity;
#endif
                if (mapped.flowLimitActive &&
                    (!flowPercentActive ||
                     (hardwareFlowLimit > 0.0f && hardwareFlowLimit < percentFlowCap))) {
                    /* spec §4.3.5：百分比上限生效是正常巡航，只有硬件上限更小时才报 FLOW */
                    fb->STATE.limitFlags |= HYD_LIMIT_FLAG_FLOW;
                }
                if (!flowPercentActive &&
                    (pumpFlowLimit > 0.0f) &&
                    (mapped.unlimitedRequestedFlow > pumpFlowLimit)) {
                    /* 百分比模式下请求流量已被 q_cap（≤ 泵上限）截住，
                     * 泵转速限幅只由 pump_converter 判定（下方 speedLimitActive） */
                    fb->STATE.limitFlags |= HYD_LIMIT_FLAG_PUMP_SPEED;
                }
            } else {
                plannerOutput->targetFlow = 0.0f;
                fb->_plannerState.lastTargetFlow = 0.0f;
                executionReference->elapsedTime = elapsed;
                executionReference->pressureReference =
                    segment->targetPressure;
                executionReference->velocityReference =
                    plannerOutput->targetVelocity;
                HYD_ReportKinematicsRuntimeFault(fb, mappingCode, segment,
                                                 executionReference);
                return false;
            }
        }

        if (segment->mode == HYD_MODE_SPEED_RAMP && segment->velocityKp > 0.0) {
            velocityInput.targetVelocity = plannerOutput->targetVelocity;
            velocityInput.actualVelocity = fb->AXIS_REF.velocity;
            velocityInput.feedforwardFlow = plannerOutput->targetFlow;
            velocityInput.kp = segment->velocityKp;
            velocityInput.deadband = segment->velocityDeadband;
            velocityInput.correctionLimit = segment->velocityCorrectionLimit;
            velocityInput.outputMin = 0.0;
            velocityInput.outputMax = segment->maxFlow;

            HYD_VelocityController_Execute(&velocityInput, &velocityOutput);
            plannerOutput->targetFlow = velocityOutput.correctedFlow;
        }
    }

    pumpInput.requestedFlow = plannerOutput->targetFlow;
    pumpInput.minimumFlow = 0.0;
    if (segment->mode == HYD_MODE_PRESSURE_CLOSED_LOOP) {
        pumpInput.minimumFlow = pressureOutput->effectiveOutputMin;
    }
    HYD_MotionControlFB_GetEffectivePumpConfig(fb, &pumpInput.flowToPumpSpeedGain,
                                               &pumpInput.pumpSpeedLimit);
    pumpInput.direction = plannerOutput->direction;
    HYD_PumpConverter_Execute(&pumpInput, pumpOutput);
#if HYD_ENABLE_FLOW_DIAGNOSTIC_TELEMETRY
    fb->STATE.maxFlow = pumpOutput->maxFlow;
#endif
    if (pumpOutput->speedLimitActive) {
        fb->STATE.limitFlags |= HYD_LIMIT_FLAG_PUMP_SPEED;
    }

    executionReference->elapsedTime = elapsed;
    /* While pushing the PI reference sits on P; completion and diagnostics
     * keep the segment target (spec 2026-12-05 §4.1). */
    executionReference->pressureReference = (segment->mode == HYD_MODE_PRESSURE_CLOSED_LOOP &&
                                             !fb->_pressureController.pushActive)
        ? rampOutput->rampedPressure
        : segment->targetPressure;
    executionReference->flowReference = pumpOutput->commandFlow;
    executionReference->velocityReference = plannerOutput->targetVelocity;
    return true;
}

static void HYD_UpdateExecutionDiagnostics(HYD_MotionControlFB* fb,
                                           const HYD_MotionSegment* segment,
                                           const HYD_ExecutionReference* executionReference,
                                           HYD_REAL elapsed) {
    HYD_REAL pressureTolerance;
    HYD_REAL flowTolerance;
    HYD_REAL positionTolerance;
    HYD_REAL velocityTolerance;
    HYD_REAL velocityReferenceAbs;
    HYD_REAL actualVelocityAbs;
    HYD_REAL settledVelocityTolerance;
    HYD_DiagnosticResult pressureResult;
    HYD_DiagnosticResult flowResult;
    HYD_DiagnosticResult velocityResult;
    HYD_DiagnosticResult positionResult;
    HYD_DiagnosticResult ceilingResult;
    HYD_DiagnosticCode priorityCode = HYD_DIAG_CODE_NONE;
    HYD_DiagnosticSeverity prioritySeverity = HYD_DIAG_SEVERITY_NONE;
    HYD_BOOL overPressure = false;
    HYD_BOOL underPressure = false;
    HYD_BOOL flowDeviation = false;
    HYD_BOOL positionDeviation = false;
    HYD_BOOL velocityDeviation = false;
    HYD_BOOL timeout = false;
    HYD_BOOL pressureCeilingExceeded = false;
    HYD_BOOL pressureCeilingViolated = false;
    HYD_REAL pressureError = 0.0;
    HYD_REAL flowError = 0.0;
    HYD_REAL velocityError = 0.0;
    HYD_REAL pressureCeilingValue = 0.0;
    HYD_REAL pressureCeilingTolerance = 0.0;
    HYD_REAL ceilingErrorValue = 0.0;  /* actual - (ceiling + tol); only meaningful when > 0 */
    HYD_BOOL ceilingActive = false;

    /* Derive suppress flags from segment elapsed time and criteria configuration.
     * isStartupPhase: determined per-criteria from its own startupSuppressTime.
     * isSwitchPhase: shared flag cleared after startup suppress window elapses. */
    HYD_BOOL isStartupPhase = false;  /* Computed per-criteria below */
    HYD_BOOL isSwitchPhase = false;

    if (fb == NULL || segment == NULL || executionReference == NULL) {
        return;
    }

    pressureTolerance = HYD_Segment_GetPressureTolerance(segment);
    flowTolerance = HYD_Segment_GetFlowTolerance(segment);
    positionTolerance = HYD_Segment_GetPositionTolerance(segment);
    velocityTolerance = HYD_Segment_GetVelocityTolerance(segment);

    /* Determine suppress phases from each criteria's own configuration and elapsed time.
     * Each diagnostic channel independently determines its startup phase based on
     * its own startupSuppressTime. Switch phase is shared across all channels. */
    isSwitchPhase = fb->_isSwitchPhase;

    {
        HYD_ErrorMonitorTolerances monitorTolerances;
        monitorTolerances.position = positionTolerance;
        monitorTolerances.velocity = velocityTolerance;
        monitorTolerances.flow     = flowTolerance;
        monitorTolerances.pressure = pressureTolerance;
        HYD_ErrorMonitor_Update(&fb->_errorMonitor,
                                &fb->AXIS_REF,
                                executionReference,
                                &monitorTolerances,
                                fb->AXIS_REF.timestamp);
    }
    HYD_UpdateMonitorPositionError(&fb->_errorMonitor,
                                   segment,
                                   &fb->AXIS_REF,
                                   fb->AXIS_REF.timestamp);
    pressureError = fb->_errorMonitor.pressureError;
    flowError = fb->_errorMonitor.flowError;
    velocityError = fb->_errorMonitor.velocityError;

    /* --- Pressure diagnostics --- */
    /* Criteria was configured once in HYD_BeginSegment; only check here. */
    if (segment->mode == HYD_MODE_PRESSURE_CLOSED_LOOP &&
        !fb->_isStopping && pressureTolerance > 0.0f) {
        isStartupPhase = HYD_IsStartupSuppressActive(elapsed, fb->_pressureCriteria.startupSuppressTime);
        if (HYD_DiagnosticCriteria_CheckPressure(&pressureResult,
                                                 &fb->_errorMonitor,
                                                 &fb->_pressureCriteria,
                                                 &fb->_pressureCriteriaState,
                                                 fb->AXIS_REF.timestamp,
                                                 elapsed,
                                                 fb->_pressureCriteria.enableStartupSuppress && isStartupPhase,
                                                 isSwitchPhase)) {
            pressureError = fb->_errorMonitor.pressureError;
            if (pressureError < -pressureTolerance) {
                overPressure = true;
            } else if (pressureError > pressureTolerance) {
                underPressure = true;
            }
            /* Check fault escalation: WARNING -> FAULT after sustained duration */
            HYD_DiagnosticCriteria_CheckFaultEscalation(&pressureResult,
                                                         &fb->_pressureCriteria,
                                                         &fb->_pressureCriteriaState,
                                                         fb->AXIS_REF.timestamp);
            if (pressureResult.severity == HYD_DIAG_SEVERITY_FAULT) {
                overPressure = true;  /* Ensure fault is propagated */
            }
        }
    } else {
        HYD_DiagnosticCriteria_ResetState(&fb->_pressureCriteriaState);
    }

    /* --- Flow diagnostics --- */
    /* Removed hardcoded elapsed > 0.1 gate; the criteria layer's
     * startup/switch suppress mechanism handles transient suppression. */
    if (flowTolerance > 0.0 && executionReference->flowReference > 0.0) {
        isStartupPhase = HYD_IsStartupSuppressActive(elapsed, fb->_flowCriteria.startupSuppressTime);
        if (HYD_DiagnosticCriteria_CheckFlow(&flowResult,
                                             &fb->_errorMonitor,
                                             &fb->_flowCriteria,
                                             &fb->_flowCriteriaState,
                                             fb->AXIS_REF.timestamp,
                                             elapsed,
                                             fb->_flowCriteria.enableStartupSuppress && isStartupPhase,
                                             isSwitchPhase)) {
            flowDeviation = true;
            flowError = fb->_errorMonitor.flowError;
            /* Check fault escalation: WARNING -> FAULT after sustained duration */
            HYD_DiagnosticCriteria_CheckFaultEscalation(&flowResult,
                                                         &fb->_flowCriteria,
                                                         &fb->_flowCriteriaState,
                                                         fb->AXIS_REF.timestamp);
            if (flowResult.severity == HYD_DIAG_SEVERITY_FAULT) {
                flowDeviation = true;
            }
        }
    } else {
        HYD_DiagnosticCriteria_ResetState(&fb->_flowCriteriaState);
    }

    /* --- Velocity diagnostics --- */
    /* No longer unconditionally reset; check when velocity tolerance is configured. */
    if (velocityTolerance > 0.0 &&
        !(fb->_isStopping && segment->mode == HYD_MODE_PRESSURE_CLOSED_LOOP)) {
        isStartupPhase = HYD_IsStartupSuppressActive(elapsed, fb->_velocityCriteria.startupSuppressTime);
        if (HYD_DiagnosticCriteria_CheckVelocity(&velocityResult,
                                                   &fb->_errorMonitor,
                                                   &fb->_velocityCriteria,
                                                   &fb->_velocityCriteriaState,
                                                   fb->AXIS_REF.timestamp,
                                                   elapsed,
                                                   fb->_velocityCriteria.enableStartupSuppress && isStartupPhase,
                                                   isSwitchPhase)) {
            velocityDeviation = true;
            velocityError = fb->_errorMonitor.velocityError;
            /* Check fault escalation */
            HYD_DiagnosticCriteria_CheckFaultEscalation(&velocityResult,
                                                         &fb->_velocityCriteria,
                                                         &fb->_velocityCriteriaState,
                                                         fb->AXIS_REF.timestamp);
            if (velocityResult.severity == HYD_DIAG_SEVERITY_FAULT) {
                velocityDeviation = true;
            }
        }
    } else {
        HYD_DiagnosticCriteria_ResetState(&fb->_velocityCriteriaState);
    }

    /* --- Pressure ceiling diagnostics (Sprint 1 spec 1.3) ---
     * Evaluated under ALL HYD_ControlMode values whenever the segment
     * configures pressureCeiling > 0 AND the current position lies inside
     * the [pressureCeilingPositionStart, pressureCeilingPositionEnd] window
     * (or the window is degenerate, in which case always-on).
     *
     * The legacy pressure criteria pipeline (CheckPressure) measures error
     * against the closed-loop reference and only runs in PRESSURE_CLOSED_LOOP
     * mode; it cannot serve as a fixed-ceiling watchdog. We drive the criteria
     * state machine directly here using the same debounce + fault-escalation
     * primitives as the standard channels:
     *   - debounce via state->lastTriggered + state->triggerStartTime
     *   - WARNING -> FAULT escalation via HYD_DiagnosticCriteria_CheckFaultEscalation
     *     (state->warningActive + state->warningStartTime)
     *
     * IMPORTANT: We do NOT pass _pressureCeilingCriteria through
     * HYD_ConfigureSegmentCriteria; that helper would clobber the
     * diagnosticCode / protectionAction / severity fields that Task 2
     * carefully configured. Ceiling criteria are static across segments.
     */
    pressureCeilingValue = HYD_Segment_GetPressureCeiling(segment);
    if (pressureCeilingValue > 0.0) {
        pressureCeilingTolerance = HYD_Segment_GetPressureCeilingTolerance(segment);
        ceilingActive = HYD_Segment_PressureCeilingActiveAt(segment, fb->AXIS_REF.position);
        if (ceilingActive) {
            HYD_DiagnosticCriteriaState* ceilingState = &fb->_pressureCeilingCriteriaState;
            HYD_DiagnosticCriteria* ceilingCriteria = &fb->_pressureCeilingCriteria;
            HYD_BOOL ceilingStartupActive = HYD_IsStartupSuppressActive(elapsed, ceilingCriteria->startupSuppressTime);
            HYD_BOOL ceilingSwitchActive = HYD_IsSwitchSuppressActive(isSwitchPhase, elapsed, ceilingCriteria->switchSuppressTime);
            HYD_BOOL ceilingSuppressed =
                (ceilingCriteria->enableStartupSuppress && ceilingStartupActive) ||
                (ceilingCriteria->enableSwitchSuppress && ceilingSwitchActive);

            /* Latch: once the criteria has escalated to FAULT, keep the
             * pressureCeilingViolated BOOL set regardless of where the
             * current cycle's pressure sits relative to ceiling+tol. This
             * must be hoisted OUT of the breach branch below: if pressure
             * dips into the hysteresis band [ceiling, ceiling+tol] while
             * already escalated, control falls into the "hold" branch
             * which does not set the BOOL — without this hoist the latch
             * would drop on those cycles. Today the FAULT freeze in
             * PublishOutputs short-circuits UpdateExecutionDiagnostics
             * after the transition cycle, but the latch is still claimed
             * as an invariant (defense-in-depth).
             *
             * The criteria state's faultEscalated flag is cleared by the
             * ResetState calls in the strict-below-ceiling branch (line
             * below), the window-exit branch, and the no-ceiling branch —
             * so this latch correctly clears on recovery. ceilingResult
             * is a transient I/O struct passed to CheckFaultEscalation;
             * downstream priority logic reads pressureCeilingViolated and
             * the spec table in HYD_Diagnostics_SetEvent, not
             * ceilingResult, so we don't write FAULT severity here. */
            if (ceilingState->faultEscalated) {
                pressureCeilingViolated = true;
            }

            ceilingErrorValue = fb->AXIS_REF.pressure - (pressureCeilingValue + pressureCeilingTolerance);

            memset(&ceilingResult, 0, sizeof(ceilingResult));

            if (ceilingSuppressed) {
                /* Within startup/switch suppression window: do not arm the
                 * trigger but also do not reset prior state. Just hold. */
            } else if (ceilingErrorValue > 0.0) {
                /* Pressure exceeds ceiling+tol — apply debounce semantics
                 * matching the standard Check* functions. */
                if (!ceilingState->lastTriggered) {
                    ceilingState->lastTriggered = true;
                    ceilingState->triggerStartTime = fb->AXIS_REF.timestamp;
                }
                if ((fb->AXIS_REF.timestamp - ceilingState->triggerStartTime) >= ceilingCriteria->debounceTime) {
                    /* Debounce passed: WARNING (DERATE) latched. */
                    pressureCeilingExceeded = true;
                    /* Seed ceilingResult as INPUT to CheckFaultEscalation:
                     * the helper reads result->triggered (criteria.c:597)
                     * and result->severity (criteria.c:604) to decide
                     * whether to advance the warning timer. */
                    ceilingResult.triggered = true;
                    ceilingResult.severity = HYD_DIAG_SEVERITY_WARNING;

                    /* WARNING -> FAULT escalation after faultEscalationTime
                     * of sustained breach. The call updates state->
                     * faultEscalated on the transition cycle; the hoisted
                     * latch above turns that into the sticky
                     * pressureCeilingViolated BOOL across subsequent
                     * cycles (including hysteresis-band hold). */
                    (void)HYD_DiagnosticCriteria_CheckFaultEscalation(&ceilingResult,
                                                                       ceilingCriteria,
                                                                       ceilingState,
                                                                       fb->AXIS_REF.timestamp);
                }
            } else if (fb->AXIS_REF.pressure < pressureCeilingValue) {
                /* Pressure dipped strictly below ceiling (not just into the
                 * tolerance band). Use this stricter threshold for hysteresis
                 * so jitter near ceiling+tol does not toggle the diagnostic.
                 * ResetState clears state->faultEscalated, which in turn
                 * drops the hoisted pressureCeilingViolated latch on the
                 * next cycle. */
                HYD_DiagnosticCriteria_ResetState(ceilingState);
            }
            /* If pressure is between ceiling and ceiling+tol, we hold state:
             * an already-armed debounce does not reset, but we also do not
             * count toward escalation. This produces the desired hysteresis
             * band [ceiling, ceiling+tol]. The hoisted latch above keeps
             * pressureCeilingViolated set on these hold cycles when the
             * criteria is already escalated. */
        } else {
            /* Position is outside the configured window: reset state so the
             * next entry starts fresh and does not carry stale duration. */
            HYD_DiagnosticCriteria_ResetState(&fb->_pressureCeilingCriteriaState);
        }
    } else {
        /* Segment did not configure a ceiling: keep state clean. */
        HYD_DiagnosticCriteria_ResetState(&fb->_pressureCeilingCriteriaState);
    }

    /* --- Position diagnostics --- */
    velocityReferenceAbs = fabs(executionReference->velocityReference);
    actualVelocityAbs = fabs(fb->AXIS_REF.velocity);
    settledVelocityTolerance = (velocityTolerance > 0.0) ? velocityTolerance : 1.0;
    /* Position deviation is only meaningful when the actuator is near the
     * target (both reference and actual velocity are near-zero). During
     * motion the position error equals remaining travel, not a fault.
     * Require both near-target position and settled velocity before
     * checking the deviation, making the diagnostic meaningful.
     * The velocityTolerance > 0 requirement was removed - if no velocity
     * tolerance is configured, the check is still gated by actual velocity
     * being below the reference velocity threshold.
     * Apply to all HYD_MODE_POSITION segments (not just HYD_END_POSITION),
     * because position tracking deviation is relevant whenever the planner
     * is driving toward a target position, regardless of end condition. */
    if (segment->mode == HYD_MODE_POSITION &&
        positionTolerance > 0.0 &&
        HYD_SegmentCompletion_IsPositionReachedRawWithDirection(
            segment,
            &fb->AXIS_REF,
            positionTolerance,
            fb->_lastActiveDirection) &&
        velocityReferenceAbs < settledVelocityTolerance &&
        actualVelocityAbs < settledVelocityTolerance) {
        isStartupPhase = HYD_IsStartupSuppressActive(elapsed, fb->_positionCriteria.startupSuppressTime);
        if (HYD_DiagnosticCriteria_CheckPosition(&positionResult,
                                                 &fb->_errorMonitor,
                                                 &fb->_positionCriteria,
                                                 &fb->_positionCriteriaState,
                                                 fb->AXIS_REF.timestamp,
                                                 elapsed,
                                                 fb->_positionCriteria.enableStartupSuppress && isStartupPhase,
                                                 isSwitchPhase)) {
            positionDeviation = true;
            /* Check fault escalation */
            HYD_DiagnosticCriteria_CheckFaultEscalation(&positionResult,
                                                         &fb->_positionCriteria,
                                                         &fb->_positionCriteriaState,
                                                         fb->AXIS_REF.timestamp);
            if (positionResult.severity == HYD_DIAG_SEVERITY_FAULT) {
                positionDeviation = true;
            }
        }
    } else {
        HYD_DiagnosticCriteria_ResetState(&fb->_positionCriteriaState);
    }

    /* --- Timeout diagnostics ---
     * Uses criteria layer for consistency with startup/switch suppress,
     * debounce, and unified diagnostic channel semantics. */
    {
        HYD_DiagnosticResult timeoutResult;
        HYD_BOOL isStartupPhaseTimeout = HYD_IsStartupSuppressActive(elapsed, fb->_timeoutCriteria.startupSuppressTime);
        if (segment->mode != HYD_MODE_PRESSURE_CLOSED_LOOP &&
            HYD_DiagnosticCriteria_CheckTimeout(&timeoutResult,
                                                &fb->_timeoutCriteria,
                                                &fb->_timeoutCriteriaState,
                                                fb->AXIS_REF.timestamp,
                                                elapsed,
                                                fb->_timeoutCriteria.enableStartupSuppress && isStartupPhaseTimeout,
                                                isSwitchPhase)) {
            timeout = true;
        }
    }

    /* Build priority diagnostic from active conditions.
     * Ordering rule: FAULT-level codes outrank WARNING-level codes; among
     * the same severity, ceiling violations outrank legacy pressure
     * deviations.  Concretely:
     *   1. timeout (FAULT)
     *   2. pressureCeilingViolated (FAULT)
     *   3. overPressure when fault-escalated (FAULT)
     *   4. pressureCeilingExceeded (WARNING)
     *   5. overPressure (WARNING)
     *   6. underPressure (WARNING or FAULT depending on escalation)
     *   7. flowDeviation
     *   8. positionDeviation
     *   9. velocityDeviation
     *  10. braking distance shortfall (WARNING, lowest priority; limit-flag only)
     */
    if (timeout) {
        priorityCode = HYD_DIAG_CODE_TIMEOUT;
        prioritySeverity = HYD_DIAG_SEVERITY_FAULT;
    } else if (pressureCeilingViolated) {
        priorityCode = HYD_DIAG_CODE_PRESSURE_CEILING_VIOLATED;
        prioritySeverity = HYD_DIAG_SEVERITY_FAULT;
    } else if (overPressure && pressureResult.severity == HYD_DIAG_SEVERITY_FAULT) {
        priorityCode = HYD_DIAG_CODE_OVER_PRESSURE;
        prioritySeverity = HYD_DIAG_SEVERITY_FAULT;
    } else if (pressureCeilingExceeded) {
        priorityCode = HYD_DIAG_CODE_PRESSURE_CEILING_EXCEEDED;
        prioritySeverity = HYD_DIAG_SEVERITY_WARNING;
    } else if (overPressure) {
        priorityCode = HYD_DIAG_CODE_OVER_PRESSURE;
        prioritySeverity = HYD_DIAG_SEVERITY_WARNING;
    } else if (underPressure) {
        priorityCode = HYD_DIAG_CODE_UNDER_PRESSURE;
        prioritySeverity = (pressureResult.severity == HYD_DIAG_SEVERITY_FAULT)
            ? HYD_DIAG_SEVERITY_FAULT : HYD_DIAG_SEVERITY_WARNING;
    } else if (flowDeviation) {
        priorityCode = HYD_DIAG_CODE_FLOW_DEVIATION;
        prioritySeverity = (flowResult.severity == HYD_DIAG_SEVERITY_FAULT)
            ? HYD_DIAG_SEVERITY_FAULT : HYD_DIAG_SEVERITY_WARNING;
    } else if (positionDeviation) {
        priorityCode = HYD_DIAG_CODE_POSITION_DEVIATION;
        prioritySeverity = (positionResult.severity == HYD_DIAG_SEVERITY_FAULT)
            ? HYD_DIAG_SEVERITY_FAULT : HYD_DIAG_SEVERITY_WARNING;
    } else if (velocityDeviation) {
        priorityCode = HYD_DIAG_CODE_VELOCITY_DEVIATION;
        prioritySeverity = (velocityResult.severity == HYD_DIAG_SEVERITY_FAULT)
            ? HYD_DIAG_SEVERITY_FAULT : HYD_DIAG_SEVERITY_WARNING;
    }

    if (priorityCode == HYD_DIAG_CODE_NONE &&
        (fb->STATE.limitFlags & HYD_LIMIT_FLAG_BRAKING_DISTANCE) != 0u) {
        priorityCode = HYD_DIAG_CODE_BRAKING_DISTANCE_INSUFFICIENT;
        prioritySeverity = HYD_DIAG_SEVERITY_WARNING;
    }

    /* After recovery is locked out, PI may stay below the process target
     * even if its ramp reference tracks the sensor. Report that condition
     * without replacing a protection action or arming the motion timeout. */
    HYD_PressureFlowStepState* step = &fb->_pressureController.flowStep;
    if (step->active && (step->settled || step->exhausted)) {
        HYD_REAL deficit = step->target - fb->AXIS_REF.pressure;
        if (!fb->_isStopping && !fb->_pressureController.reliefActive &&
            !fb->_pressureController.pushActive && deficit > HYD_THRESH_PRESSURE_PUSH_LAG_BAR &&
            deficit > pressureTolerance) {
            if (step->underScans < HYD_PRESSURE_STEP_UNDER_SCANS) ++step->underScans;
        } else {
            step->underScans = 0U;
        }
        if (step->underScans == HYD_PRESSURE_STEP_UNDER_SCANS) {
            underPressure = true;
            if (priorityCode == HYD_DIAG_CODE_NONE) {
                pressureError = deficit;
                priorityCode = HYD_DIAG_CODE_UNDER_PRESSURE;
                prioritySeverity = HYD_DIAG_SEVERITY_WARNING;
            }
        }
    }

    if (priorityCode != HYD_DIAG_CODE_NONE) {
        HYD_Diagnostics_SetEvent(&fb->DIAGNOSTIC, priorityCode, prioritySeverity);
    } else {
        HYD_Diagnostics_Clear(&fb->DIAGNOSTIC);
    }

    fb->DIAGNOSTIC.overPressure = overPressure;
    fb->DIAGNOSTIC.underPressure = underPressure;
    fb->DIAGNOSTIC.flowDeviation = flowDeviation;
    fb->DIAGNOSTIC.positionDeviation = positionDeviation;
    fb->DIAGNOSTIC.velocityDeviation = velocityDeviation;
    fb->DIAGNOSTIC.timeout = timeout;
    fb->DIAGNOSTIC.pressureCeilingExceeded = pressureCeilingExceeded;
    fb->DIAGNOSTIC.pressureCeilingViolated = pressureCeilingViolated;
    fb->DIAGNOSTIC.pressureError = pressureError;
    fb->DIAGNOSTIC.flowError = flowError;
    fb->DIAGNOSTIC.velocityError = velocityError;
    fb->DIAGNOSTIC.flags = HYD_Diagnostics_GetFlagMask(&fb->DIAGNOSTIC);

    /* Clear switch phase using the unified transition window end time,
     * not tied to any single criteria's startup suppress time. */
    if (fb->_isSwitchPhase && fb->_switchSuppressEndTime > 0.0 && elapsed >= fb->_switchSuppressEndTime) {
        fb->_isSwitchPhase = false;
    }
}

static HYD_BOOL HYD_PrepareMotionStopRequest(HYD_MotionControlFB* fb,
                                             const HYD_MotionSegment* segment,
                                             HYD_REAL velocity,
                                             HYD_OutputLimiterInput* limiter,
                                             HYD_ExecutionReference* references) {
    HYD_ActuationMapperOutput mapped;
    HYD_DiagnosticCode code = HYD_DIAG_CODE_NONE;
    HYD_REAL flowLimit = segment->maxFlow;
    HYD_REAL pumpFlowLimit = HYD_GetPumpFlowLimit(fb);
    if (pumpFlowLimit > 0.0f && pumpFlowLimit < flowLimit) {
        flowLimit = pumpFlowLimit;
    }
    references->velocityReference = velocity;
    if (!HYD_MotionControlFB_MapTemplateVelocity(fb, segment, velocity,
                                                 flowLimit, &mapped, &code)) {
        references->flowReference = 0.0f;
        HYD_ReportKinematicsRuntimeFault(fb, code, segment, references);
        return false;
    }
    limiter->requestedFlow = mapped.requestedFlow;
    limiter->requestedPumpSpeed = HYD_ClampReal(mapped.requestedFlow * limiter->flowToPumpSpeedGain,
                                                0.0f, limiter->pumpSpeedLimit);
    return true;
}

HYD_TIME HYD_ResolveStopRampSeconds(HYD_REAL startMagnitude,
                                    HYD_REAL referenceMagnitude,
                                    HYD_TIME configuredSeconds)
{
    HYD_REAL magnitude = fabs(startMagnitude);
    HYD_REAL reference = fabs(referenceMagnitude);
    HYD_TIME limit = (isfinite(configuredSeconds) && configuredSeconds > 0.0)
        ? configuredSeconds : 0.0;
    HYD_TIME scaled;

    if (!isfinite(magnitude) || !isfinite(reference) || reference <= 0.0) {
        return limit;
    }
    scaled = limit * (magnitude / reference);
    if (!isfinite(scaled) || scaled < 0.0) {
        return 0.0;
    }
    return (scaled < limit) ? scaled : limit;
}

/* Stop 入口按参考速度锁存斜坡时长（spec 2026-12-19 §4.2）。任何一步不满足就不锁存，
 * 运行分支走逐拍公式。contextValid / contextCrossingVelocity 是清除前读出的连续绝对
 * 上下文，位置段据此按剩余距离和终点速度加下限。 */
static void HYD_LatchStopRamp(HYD_MotionControlFB* fb,
                              HYD_BOOL contextValid,
                              HYD_REAL contextCrossingVelocity) {
    const HYD_MotionSegment* segment = &fb->_activeSegment;
    HYD_REAL stopMs;
    HYD_TIME tDec;
    HYD_REAL vSeg;
    HYD_REAL vRef;
    HYD_REAL v0;
    HYD_REAL mech = 0.0f;
    HYD_REAL ratio = 0.0f;
    HYD_REAL flow = 0.0f;
    HYD_DiagnosticCode code = HYD_DIAG_CODE_NONE;
    HYD_MotionDirection direction;
    HYD_TIME rampSeconds;
    HYD_TIME legacySeconds;
    HYD_REAL sRem;
    HYD_REAL v0d;
    HYD_REAL vEnd;
    HYD_REAL sAvail;
    HYD_REAL aDist;

    fb->_stopRampLatched = false;
    fb->_stopRampSeconds = 0.0f;
    if (!isfinite(fb->_params.stopReferenceVelocity) ||
        fb->_params.stopReferenceVelocity <= 0.0f) {
        return;
    }
    if (segment->mode != HYD_MODE_POSITION && segment->mode != HYD_MODE_SPEED_RAMP) {
        return;
    }

    stopMs = (fb->_stopDeceleration > 0.0f)
        ? fb->_stopDeceleration
        : ((segment->maxDeceleration > 0.0f) ? segment->maxDeceleration : segment->maxAcceleration);
    tDec = HYD_MotionTimeMsToSeconds(stopMs);
    vSeg = fabs(segment->maxVelocity);
    if (!(tDec > 0.0) || !isfinite(vSeg) || !(vSeg > 0.0f)) {
        return;
    }

    vRef = HYD_MotionUtils_MinReal(vSeg, fb->_params.stopReferenceVelocity);
    direction = HYD_ResolveVelocityGainDirection(fb, segment);
    if (HYD_MotionControlFB_ResolveMaxTemplateVelocity(fb, fb->AXIS_REF.position,
                                                       fb->AXIS_REF.position, direction,
                                                       &mech, &ratio, &flow, &code) &&
        isfinite(mech) && mech > 0.0f) {
        vRef = HYD_MotionUtils_MinReal(vRef, mech);
    }

    v0 = fabs(fb->_stopStartVel);
    if (!isfinite(v0)) {
        return;
    }
    /* v0 ≥ V_ref 直接用满 T_dec（§4.2），不经 v0 / V_ref：V_ref 极小时该比值上溢，
     * HYD_ResolveStopRampSeconds 会返回 0。 */
    rampSeconds = (v0 >= vRef) ? tDec : HYD_ResolveStopRampSeconds(v0, vRef, tDec);
    /* 距离约束：只对朝目标运动的 END_POSITION 位置段；到达目标时指令不超过终点速度，
     * 滞后余量内（s_avail <= 0）先置 0，再由下面的下限抬到旧斜坡。 */
    if (segment->mode == HYD_MODE_POSITION && segment->endCondition == HYD_END_POSITION) {
        sRem = HYD_ProjectOnDriveDirection(fb, segment->targetPosition - fb->AXIS_REF.position);
        v0d = HYD_ProjectOnDriveDirection(fb, fb->_stopStartVel);
        vEnd = contextValid ? HYD_ClampReal(fabs(contextCrossingVelocity), 0.0f, vSeg) : 0.0f;
        if (sRem > 0.0f && v0d > vEnd) {
            sAvail = sRem - v0d * fb->_params.responseDelayMs * 0.001f;
            if (sAvail <= 0.0f) {
                rampSeconds = 0.0;
            } else {
                aDist = (v0d * v0d - vEnd * vEnd) / (2.0f * sAvail);
                if (aDist > vRef / tDec) {
                    rampSeconds = HYD_MotionUtils_MinReal(rampSeconds, v0d / aDist);
                }
            }
        }
    }
    /* 下限：不比参数 49 = 0 的旧斜坡更急（用户 2026-12-19 决定）。 */
    legacySeconds = HYD_ResolveStopRampSeconds(v0, vSeg, tDec);
    if (rampSeconds < legacySeconds) {
        rampSeconds = legacySeconds;
    }
    if (isfinite(rampSeconds) && rampSeconds >= 0.0) {
        fb->_stopRampSeconds = rampSeconds;
        fb->_stopRampLatched = true;
    }
}

static void HYD_UpdateStopCompletion(HYD_MotionControlFB* fb,
                                     const HYD_MotionSegment* segment,
                                     HYD_REAL decelMag,
                                     HYD_TIME stopElapsed,
                                     HYD_REAL stopTimeMs) {
    HYD_BOOL simulatedPressureStop = fb->_useSimulation &&
        segment->mode == HYD_MODE_PRESSURE_CLOSED_LOOP;
    if (simulatedPressureStop ||
        (decelMag < HYD_THRESH_STOP_DECEL_DONE_MAG &&
         fabs(fb->AXIS_REF.velocity) < HYD_THRESH_STOP_VEL_DONE_MAG)) {
        fb->_isStopping = false;
        fb->_stopStartVel = 0.0f;
        fb->_stopDeceleration = 0.0f;
        fb->_stopRampLatched = false;
        fb->_stopRampSeconds = 0.0f;
        fb->_directSessionState = HYD_DIRECT_SESSION_DONE;
        HYD_ClearDirectPendingSlot(fb);
        HYD_SafetyStateManager_ApplyIdleState(fb, true, false);
        HYD_StateReporter_SetFbState(fb, HYD_FB_STATE_DONE);
    } else {
        /* Keep the watchdog armed for residual motion even if the original
         * command was zero. Pressure segments use the natural settling floor. */
        HYD_TIME idealStopTime = HYD_MotionTimeMsToSeconds(stopTimeMs);
        HYD_REAL stopTimeoutLimit = HYD_THRESH_STOP_TIMEOUT_IDEAL_MULT * idealStopTime +
                                    HYD_THRESH_STOP_TIMEOUT_SLACK_S;
        HYD_TIME configuredStopTimeout = HYD_Segment_GetTimeoutLimit(segment);
        if (configuredStopTimeout > 0.0f) {
            stopTimeoutLimit = configuredStopTimeout;
        } else if (stopTimeoutLimit < HYD_THRESH_STOP_TIMEOUT_NATURAL_MIN_S) {
            stopTimeoutLimit = HYD_THRESH_STOP_TIMEOUT_NATURAL_MIN_S;
        }
        if (stopElapsed > stopTimeoutLimit) {
            fb->_directSessionState = HYD_DIRECT_SESSION_FAULT;
            HYD_StateReporter_ReportFault(fb,
                                          HYD_DIAG_CODE_TIMEOUT,
                                          HYD_GetCurrentSegmentTime(fb),
                                          segment,
                                          &fb->STATE.references);
            HYD_SafetyStateManager_EnterFaultStop(fb);
        }
    }
}

/* Never feed the derated command back into the pre-protection ramp.
 * Keep the final rise guard through the last ramp scan and any catch-up. */
static void HYD_LimitPressureFlowStep(HYD_MotionControlFB* fb, HYD_REAL gain,
                                      HYD_REAL risePerScan, HYD_BOOL derated,
                                      HYD_PumpConverterOutput* pump) {
    HYD_PressureFlowStepState* step = &fb->_pressureController.flowStep;
    HYD_BOOL relief = fb->_pressureController.reliefActive;
    if (!step->active && !step->reconnect) return;

    if (step->wasLimited && !derated) step->reconnect = true;
    step->wasLimited = derated;
    if (relief) step->reconnect = true;
    if (pump->commandFlow > 0.0f &&
        (step->capReduced || step->rising || step->recovering || step->reconnect)) {
        HYD_REAL delta = HYD_PressureFlowStepDelta(step, risePerScan);
        HYD_REAL last = fb->_lastCommandedFlow > 0.0f ? fb->_lastCommandedFlow : 0.0f;
        HYD_REAL limit = HYD_MotionUtils_MinReal(step->admitted, last + delta);
        /* A target drop can brake below the last request. Catch up from the lower output. */
        step->reconnect = relief || (step->capReduced && step->reconnect) || pump->commandFlow > limit;
        if (pump->commandFlow > limit) {
            pump->commandFlow = limit;
            pump->pumpSpeed = limit * gain;
            fb->STATE.limitFlags |= HYD_LIMIT_FLAG_FLOW;
        }
    }
    if (step->admitted >= step->hardCap) step->rising = false;
    if (!step->valid) memset(step, 0, sizeof(*step));  /* low-target exit */
}

static void HYD_MotionControlFB_RunRunningState(HYD_MotionControlFB* fb) {
    HYD_DiagnosticCode code = HYD_DIAG_CODE_NONE;
    const HYD_MotionSegment* segment;
    HYD_REAL elapsed;
    HYD_REAL deltaTime;
    HYD_REAL pressureOutputMax = 0.0f;
    HYD_REAL flowRisePerScan = 0.0f;
    HYD_TIME stopElapsed = 0.0f;
    HYD_REAL stopTimeMs = 0.0f;
    HYD_REAL decelMag = 0.0f;
    HYD_RampControllerOutput rampOutput;
    HYD_MotionPlannerOutput plannerOutput;
    HYD_PressureControllerOutput pressureOutput;
    HYD_PumpConverterOutput pumpOutput;
    HYD_PumpConverterInput reversalInput;
    HYD_OutputLimiterInput limiterInput;
    HYD_OutputLimiterOutput limiterOutput;
    HYD_ExecutionReference executionReference;

    if (fb == NULL) {
        return;
    }

    if (!fb->_activeSegmentValid) {
        HYD_StateReporter_ReportFault(fb,
                        HYD_DIAG_CODE_INTERNAL_ERROR,
                        fb->AXIS_REF.timestamp,
                        NULL,
                        &fb->STATE.references);
        return;
    }

    segment = &fb->_activeSegment;

    if ((fb->_activeSegmentSource == HYD_SEGMENT_SOURCE_RECIPE &&
         fb->STATE.currentSegmentIndex >= fb->RECIPE_SIZE) ||
        (fb->_activeSegmentSource == HYD_SEGMENT_SOURCE_DIRECT &&
         fb->STATE.currentSegmentIndex != HYD_MAX_SEGMENTS) ||
        (fb->_activeSegmentSource == HYD_SEGMENT_SOURCE_NONE)) {
        HYD_StateReporter_ReportFault(fb,
                        HYD_DIAG_CODE_INTERNAL_ERROR,
                        fb->AXIS_REF.timestamp,
                        NULL,
                        &fb->STATE.references);
        return;
    }

    if (!HYD_MotionUtils_AxisRefIsValid(&fb->AXIS_REF)) {
        HYD_StateReporter_ReportFault(fb,
                        HYD_DIAG_CODE_SENSOR_FAULT,
                        fb->AXIS_REF.timestamp,
                        segment,
                        &fb->STATE.references);
        return;
    }

    if (!HYD_UseSimulationFixedStep(fb) &&
        fb->_lastFeedbackTimestamp >= 0.0 &&
        fb->AXIS_REF.timestamp < fb->_lastFeedbackTimestamp) {
        HYD_StateReporter_ReportFault(fb,
                        HYD_DIAG_CODE_TIMESTAMP_ROLLBACK,
                        fb->AXIS_REF.timestamp,
                        segment,
                        &fb->STATE.references);
        return;
    }
    deltaTime = HYD_GetRunningDeltaTime(fb);
    HYD_UpdateMotionRate(fb, deltaTime);

    {
        HYD_REAL effectiveGain, effectiveLimit;
        HYD_MotionControlFB_GetEffectivePumpConfig(fb, &effectiveGain, &effectiveLimit);
        if (segment->mode == HYD_MODE_PRESSURE_CLOSED_LOOP) {
            HYD_REAL fullScale = HYD_MotionControlFB_GetPressureModeMaxFlow(fb);
            HYD_REAL riseMs = fb->_params.pressureFlowRiseTimeMs;
            pressureOutputMax = HYD_MotionUtils_MinReal(segment->maxFlow, fullScale);
            /* Parameter 48 uses the same 100% as PressureHandle, independent
             * of the current cap. A sub-cycle rise admits at most full scale. */
            if (riseMs > 0.0f) {
                const HYD_REAL cycleMs = HYD_DEFAULT_RBF_PID_SAMPLING_PERIOD * 1000.0f;
                flowRisePerScan = riseMs > cycleMs ? fullScale * (cycleMs / riseMs) : fullScale;
            }
        }
        if (!HYD_PumpConverter_ValidateConfig(effectiveGain,
                                              effectiveLimit,
                                              &code) ||
            !HYD_RecipeValidator_ValidateSegment(segment,
                                                 fb->STATE.currentSegmentIndex,
                                                 &code,
                                                 &fb->cylinderConfig) ||
            (segment->mode == HYD_MODE_PRESSURE_CLOSED_LOOP && pressureOutputMax <= 0.0f)) {
            HYD_StateReporter_ReportFault(fb,
                            code != HYD_DIAG_CODE_NONE
                                ? code : HYD_DIAG_CODE_RUNTIME_CONFIG_INVALID,
                            fb->AXIS_REF.timestamp,
                            segment,
                            &fb->STATE.references);
            return;
        }
    }

    elapsed = HYD_GetSegmentElapsedTime(fb);
    if (elapsed < 0.0) {
        elapsed = 0.0;
    }

    if (!HYD_ExecuteActiveSegmentControl(fb,
                                         segment,
                                         elapsed,
                                         deltaTime,
                                         pressureOutputMax,
                                         flowRisePerScan,
                                         &rampOutput,
                                         &plannerOutput,
                                         &pressureOutput,
                                         &pumpOutput,
                                         &executionReference)) {
        return;
    }
    fb->_lastFeedbackTimestamp = HYD_GetCurrentSegmentTime(fb);
    fb->_simLastFeedbackTick = fb->_simTick;
    HYD_UpdateExecutionDiagnostics(fb, segment, &executionReference, elapsed);
    {
        HYD_VpTransferResult vpResult;
        HYD_VpTransfer_Evaluate(segment, &fb->AXIS_REF, &executionReference, &vpResult);
        if (segment->vpTransferLatch && fb->STATE.vpTransferReady) {
            /* Latch mode: once triggered, hold until segment end (PrimeSegmentControllers clears it). */
        } else {
            fb->STATE.vpTransferReady = vpResult.ready;
            fb->STATE.vpTransferReason = (HYD_UINT8)vpResult.reason;
        }
    }

    HYD_MotionControlFB_GetEffectivePumpConfig(fb, &limiterInput.flowToPumpSpeedGain,
                                               &limiterInput.pumpSpeedLimit);
    if (fb->_pressureController.flowStep.valid) {
        fb->_pressureController.flowStep.preRequest = pumpOutput.commandFlow;
    }
    limiterInput.requestedFlow = pumpOutput.commandFlow;
    limiterInput.requestedPumpSpeed = pumpOutput.pumpSpeed;
    limiterInput.minimumFlow = (segment->mode == HYD_MODE_PRESSURE_CLOSED_LOOP)
        ? pressureOutput.effectiveOutputMin : 0.0;
    limiterInput.protectionAction = fb->DIAGNOSTIC.protectionAction;
    limiterInput.derateRatio = HYD_Segment_GetDerateRatio(segment);

    /* 压力限制参数：位置/速度运动段取 segment.maxPressure 和
     * fb.PRESSURE_LIMIT 中较小的非零值。压力闭环段由压力控制器自身
     * 管理目标压力，不复用本段运动限幅状态。 */
    {
        HYD_REAL segMax = segment->maxPressure;
        HYD_REAL fbMax = fb->PRESSURE_LIMIT;
        HYD_REAL effective = 0.0;
        if (segment->mode == HYD_MODE_POSITION ||
            segment->mode == HYD_MODE_SPEED_RAMP) {
            if (segMax > 0.0 && fbMax > 0.0) {
                effective = (segMax < fbMax) ? segMax : fbMax;
            } else if (segMax > 0.0) {
                effective = segMax;
            } else if (fbMax > 0.0) {
                effective = fbMax;
            }
        }
        limiterInput.effectiveMaxPressure = effective;
    }
    limiterInput.actualPressure = fb->AXIS_REF.pressure;
    limiterInput.pressureLimitKp = fb->_params.pressureLimitKp;
    limiterInput.pressureLimitKi = fb->_params.pressureLimitKi;
    limiterInput.previousCommandFlow = fb->_lastCommandedFlow;
    limiterInput.deltaTime = deltaTime;

    /* 限压制动点交接（spec 2026-12-10 §4.1–§4.5）：7 个字段每拍无条件赋值（含 Stop 拍），
     * 是否启用由 HYD_OutputLimiter_IsBrakeEnabled 判断；参数 46 = 0 时不启用。 */
    limiterInput.pressureLimitBrakeMarginBar = fb->_params.pressureLimitBrakeBar;
    limiterInput.pressureLimitKq = (fb->_params.pressureLimitKq > 0.0f)
        ? fb->_params.pressureLimitKq : fb->_params.kqBarPerSecRpm;
    limiterInput.ksysBarPerRpm = fb->_params.ksysBarPerRpm;
    limiterInput.velocityToFlowGain = segment->velocityToFlowGain;
    limiterInput.drivenVelocity = HYD_ProjectOnDriveDirection(fb, fb->AXIS_REF.velocity);
    limiterInput.hasTargetPosition = (segment->mode == HYD_MODE_POSITION) ? true : false;
    limiterInput.remainingStroke = HYD_ProjectOnDriveDirection(
        fb, segment->targetPosition - fb->AXIS_REF.position);

    /* 软限位参数（使用电子尺位置反馈） */
    limiterInput.actualPosition = fb->AXIS_REF.position;
    limiterInput.strokeMm = fb->cylinderConfig.strokeMm;
    limiterInput.softLimitRetractMm = fb->cylinderConfig.softLimitRetractMm;
    limiterInput.softLimitBandMm = fb->cylinderConfig.softLimitBandMm;
    limiterInput.direction = segment->direction;
    limiterInput.currentTime = fb->AXIS_REF.timestamp;

    /* 制动模式：下限放开到反转卸压，限压器只在 P > Plim 时使用（spec 2026-12-10 §4.4 第 5 条） */
    if (HYD_OutputLimiter_IsBrakeEnabled(&limiterInput)) {
        limiterInput.minimumFlow = HYD_GetPressureReliefFlow(fb);
    }

    /* 压力闭环段允许小幅负流量/负转速，用于快速卸压 */
    limiterInput.allowNegativeFlow = limiterInput.minimumFlow < 0.0;

    if (fb->_isStopping) {
        stopElapsed = HYD_GetStopElapsedTime(fb);
        stopTimeMs = (fb->_stopDeceleration > 0.0f)
            ? fb->_stopDeceleration
            : ((segment->maxDeceleration > 0.0f) ? segment->maxDeceleration : segment->maxAcceleration);
        HYD_REAL startMag = fabs(fb->_stopStartVel);
        if (fb->_stopRampLatched) {
            /* <= 0 means the entry decided to cut the command this scan (spec 2026-12-19 §4.3). */
            decelMag = (fb->_stopRampSeconds > 0.0)
                ? startMag - (startMag / fb->_stopRampSeconds) * stopElapsed
                : 0.0f;
        } else {
            /* 有效斜坡时长按速度变化量缩放：满速起停仍用配置时长，
             * 低速起停按 |v0|/v_seg 比例缩短，可短于一个控制周期。 */
            HYD_TIME stopRampSeconds = HYD_ResolveStopRampSeconds(
                startMag, segment->maxVelocity, HYD_MotionTimeMsToSeconds(stopTimeMs));
            HYD_REAL rate = (stopRampSeconds > 0.0)
                ? startMag / stopRampSeconds
                : 0.0f;
            decelMag = startMag - rate * stopElapsed;
        }
        if (decelMag < 0.0f) {
            decelMag = 0.0f;
        }
        /* For pressure Stop the ramp gates completion only. */
        if (segment->mode != HYD_MODE_PRESSURE_CLOSED_LOOP) {
            plannerOutput.targetVelocity = (fb->_stopStartVel < 0.0f) ? -decelMag : decelMag;
            if (!HYD_PrepareMotionStopRequest(fb, segment, plannerOutput.targetVelocity,
                                              &limiterInput, &executionReference)) {
                return;
            }
        }
    }

    /* 使用带保护状态的扩展版本（支持压力限制 + 软限位 + debounce + 故障升级） */
    HYD_OutputLimiter_ExecuteWithProtection(&limiterInput, &fb->_limiterState, &limiterOutput);

    pumpOutput.commandFlow = limiterOutput.commandFlow;
    pumpOutput.pumpSpeed = limiterOutput.pumpSpeed;

    /* Normal segment handovers use the planner/limiter result directly. Keep
     * the converter slew only as a sign-reversal guard so a pressure or safety
     * path cannot cross pump zero in one control cycle. */
    if (!fb->_isStopping &&
        ((fb->PUMP_SPEED > 0.0 && pumpOutput.pumpSpeed < 0.0) ||
         (fb->PUMP_SPEED < 0.0 && pumpOutput.pumpSpeed > 0.0))) {
        memset(&reversalInput, 0, sizeof(reversalInput));
        reversalInput.requestedFlow = pumpOutput.commandFlow;
        reversalInput.minimumFlow = limiterInput.minimumFlow;
        reversalInput.flowToPumpSpeedGain = limiterInput.flowToPumpSpeedGain;
        reversalInput.pumpSpeedLimit = limiterInput.pumpSpeedLimit;
        reversalInput.direction = segment->direction;
        HYD_PumpConverter_ApplySlewLimit(
            &reversalInput,
            fb->PUMP_SPEED,
            (deltaTime > 0.0) ? deltaTime : HYD_DEFAULT_SIM_CYCLE_TIME,
            HYD_PUMP_DEFAULT_ACCELERATION_RPM_PER_SECOND,
            HYD_PUMP_DEFAULT_DECELERATION_RPM_PER_SECOND,
            &pumpOutput);
        /* Reversal slew can carry a positive command from the previous scan. */
        if (segment->mode == HYD_MODE_PRESSURE_CLOSED_LOOP &&
            pumpOutput.commandFlow > pressureOutputMax) {
            pumpOutput.commandFlow = pressureOutputMax;
            pumpOutput.pumpSpeed = pressureOutputMax * limiterInput.flowToPumpSpeedGain;
            fb->STATE.limitFlags |= HYD_LIMIT_FLAG_FLOW;
        }
    }

    if (!fb->_isStopping && segment->mode == HYD_MODE_PRESSURE_CLOSED_LOOP) {
        HYD_LimitPressureFlowStep(fb, limiterInput.flowToPumpSpeedGain, flowRisePerScan,
                                  limiterOutput.derated, &pumpOutput);
    }
    plannerOutput.targetFlow = pumpOutput.commandFlow;
    executionReference.flowReference = pumpOutput.commandFlow;
    /* 对外限压标志：实际压力已到限压值（spec 2026-12-10 §4.6）；参数 46 = 0 时等同 pressureLimitActive */
    if (limiterOutput.pressureLimitReached) {
        fb->STATE.limitFlags |= HYD_LIMIT_FLAG_PRESSURE;
    }
    if (limiterOutput.softLimitActive) {
        fb->STATE.limitFlags |= HYD_LIMIT_FLAG_SOFT;
    }
    if (limiterOutput.derated) {
        fb->STATE.limitFlags |= HYD_LIMIT_FLAG_DERATE;
    }

    /* 段压力限幅是运行状态，由工艺层判断堵转；软限位越界仍由库停止。 */
    if (limiterOutput.diagnosticCode == HYD_DIAG_CODE_SOFT_LIMIT_VIOLATED) {
        fb->DIAGNOSTIC.protectionAction = HYD_PROTECTION_ACTION_STOP;
        fb->DIAGNOSTIC.code = limiterOutput.diagnosticCode;
        fb->DIAGNOSTIC.severity = HYD_DIAG_SEVERITY_FAULT;
    } else if (limiterOutput.diagnosticCode != HYD_DIAG_CODE_NONE &&
               fb->DIAGNOSTIC.protectionAction < HYD_PROTECTION_ACTION_DERATE) {
        /* WARNING 级：仅在当前无更高优先级保护时设置 */
        fb->DIAGNOSTIC.code = limiterOutput.diagnosticCode;
        fb->DIAGNOSTIC.severity = HYD_DIAG_SEVERITY_WARNING;
    }

    if (fb->_pressureController.flowStep.active) {
        HYD_PressureControllerState* state = &fb->_pressureController;
        HYD_PressureFlowStepState* step = &state->flowStep;
        if (limiterOutput.derated || step->preRequest != pumpOutput.commandFlow ||
            fb->DIAGNOSTIC.protectionAction == HYD_PROTECTION_ACTION_STOP) {
            step->trackLeft = 0U;
            step->gap = 0.0f;
        }
        /* Only undo integration which deepens downstream saturation. */
        if (!fb->_isStopping && fb->DIAGNOSTIC.protectionAction != HYD_PROTECTION_ACTION_STOP &&
            pressureOutput.appliedStrategy == HYD_PRESSURE_CONTROLLER_PI && !state->pushActive &&
            !pressureOutput.trackingApplied && !pressureOutput.reliefActive &&
            (pressureOutput.integralTerm - pressureOutput.previousIntegral) *
                (pressureOutput.outputFlow - pumpOutput.commandFlow) > 0.0f) {
            pressureOutput.integralTerm = state->integralOutput = pressureOutput.previousIntegral;
        }
    }
    fb->_lastCommandedFlow = pumpOutput.commandFlow;

    if (fb->DIAGNOSTIC.protectionAction == HYD_PROTECTION_ACTION_STOP &&
        (!fb->_isStopping || segment->mode == HYD_MODE_PRESSURE_CLOSED_LOOP)) {
        fb->_directSessionState = HYD_DIRECT_SESSION_FAULT;
        HYD_SafetyStateManager_EnterFaultStop(fb);
        HYD_StateReporter_RecordDiagnosticEvent(fb, fb->AXIS_REF.timestamp, segment, &executionReference);
        return;
    }
    if (fb->_isStopping) {
        fb->_plannerState.lastTargetFlow = pumpOutput.commandFlow;
        HYD_StateReporter_ReportExecution(fb, &plannerOutput, &pumpOutput, &executionReference,
                                          pressureOutput.appliedStrategy, &pressureOutput,
                                          &fb->DIAGNOSTIC);
        fb->_simFeedback.targetPosition = segment->targetPosition;
        fb->_simFeedback.targetVelocity = plannerOutput.targetVelocity;
        fb->_simFeedback.targetFlow = pumpOutput.commandFlow;
        fb->_simFeedback.targetPressure = executionReference.pressureReference;
        fb->_simFeedback.valid = true;
        HYD_UpdateStopCompletion(fb, segment, decelMag, stopElapsed, stopTimeMs);
        return;
    }

    if (HYD_ShouldCutoverDirectBlend(fb, segment)) {
        HYD_RecordDirectExecutionCompleted(fb);
        (void)HYD_StartPendingDirectSlot(fb, fb->AXIS_REF.timestamp, true);
        return;
    }

    if (fb->_directOwnerKind == HYD_DIRECT_CMD_MOVE_CONTINUOUS_ABSOLUTE &&
        fb->_directContinuousAbsolute.valid &&
        fb->_directContinuousAbsolute.phase == HYD_CONTABS_PHASE_APPROACH &&
        HYD_SegmentCompletion_IsPositionReachedRawWithDirection(
            segment,
            &fb->AXIS_REF,
            HYD_Segment_GetPositionTolerance(segment),
            fb->_lastActiveDirection)) {
        fb->_directContinuousAbsolute.positionReachedLatched = true;
        if (fabs(fb->_directContinuousAbsolute.sustainVelocity) <=
            HYD_THRESH_DECEL_TARGET_VEL_DONE) {
            /* A zero terminal velocity is a finite positioning stop, not a
             * zero-speed continuous segment. Keep the position planner active
             * so its deceleration output continues until measured feedback is
             * settled and normal position completion can finish the ticket. */
            fb->_directContinuousAbsolute.phase = HYD_CONTABS_PHASE_STOPPING;
        } else {
            HYD_MotionSegment sustainSegment =
                HYD_BuildContinuousAbsoluteSustainSegment(
                    fb, &fb->_directContinuousAbsolute, segment);
            HYD_DirectContinuityState continuityState;

            HYD_CaptureDirectContinuityState(fb, &continuityState, false);
            fb->_directContinuousAbsolute.phase = HYD_CONTABS_PHASE_SUSTAIN;
            if (!limiterOutput.pressureLimitActive &&
                HYD_IsContinuousAbsoluteVelocityReached(segment,
                                                        fb->AXIS_REF.velocity,
                                                        fb->_directContinuousAbsolute.sustainVelocity)) {
                fb->_directContinuousAbsolute.inEndVelocityLatched = true;
            }

            fb->_previousSegmentMode = fb->_activeSegment.mode;
            HYD_StateReporter_ResetTransitionFlags(fb);
            fb->_activeSegment = sustainSegment;
            fb->_activeSegmentValid = true;
            fb->_activeSegmentSource = HYD_SEGMENT_SOURCE_DIRECT;
            fb->_segmentStartTime = fb->AXIS_REF.timestamp;
            if (!HYD_PrimeSegmentControllers(
                    fb, &fb->_activeSegment, fb->AXIS_REF.timestamp, false)) {
                return;
            }
            HYD_RestoreDirectContinuityState(fb, &continuityState);
            HYD_StateReporter_SetPlannedDirection(fb, fb->_activeSegment.direction);
            HYD_StateReporter_SetFbState(fb, HYD_FB_STATE_STARTING);
            return;
        }
    }

    if (fb->_directOwnerKind == HYD_DIRECT_CMD_MOVE_CONTINUOUS_ABSOLUTE &&
        fb->_directContinuousAbsolute.valid &&
        fb->_directContinuousAbsolute.phase == HYD_CONTABS_PHASE_STOPPING &&
        !fb->_directContinuousAbsolute.inEndVelocityLatched &&
        HYD_IsContinuousAbsoluteVelocityReached(segment,
                                                fb->AXIS_REF.velocity,
                                                fb->_directContinuousAbsolute.sustainVelocity)) {
        fb->_directContinuousAbsolute.inEndVelocityLatched = true;
    }

    if (HYD_RunRunningStateCompletion(fb, segment, &plannerOutput, &executionReference)) {
        return;
    }

    if (fb->_directOwnerKind == HYD_DIRECT_CMD_MOVE_CONTINUOUS_ABSOLUTE &&
        fb->_directContinuousAbsolute.valid &&
        fb->_directContinuousAbsolute.phase == HYD_CONTABS_PHASE_SUSTAIN &&
        !fb->_directContinuousAbsolute.inEndVelocityLatched &&
        HYD_IsContinuousAbsoluteVelocityReached(segment,
                                                fb->AXIS_REF.velocity,
                                                fb->_directContinuousAbsolute.sustainVelocity)) {
        fb->_directContinuousAbsolute.inEndVelocityLatched = true;
    }

    HYD_StateReporter_ReportExecution(fb,
                                      &plannerOutput,
                                      &pumpOutput,
                                      &executionReference,
                                      pressureOutput.appliedStrategy,
                                      &pressureOutput,
                                      &fb->DIAGNOSTIC);
    HYD_StateReporter_SetSegmentSource(fb, fb->_activeSegmentSource);
    HYD_StateReporter_RecordDiagnosticEvent(fb, fb->AXIS_REF.timestamp, segment, &executionReference);

    fb->_simFeedback.targetPosition = segment->targetPosition;
    fb->_simFeedback.targetVelocity = plannerOutput.targetVelocity;
    fb->_simFeedback.targetFlow     = pumpOutput.commandFlow;
    fb->_simFeedback.targetPressure = executionReference.pressureReference;
    fb->_simFeedback.valid          = true;

    fb->SEGMENT_COMPLETED = false;
}

/* Returns true if the segment completed and the caller should return immediately. */
static HYD_BOOL HYD_RunRunningStateCompletion(HYD_MotionControlFB* fb,
                                              const HYD_MotionSegment* segment,
                                              const HYD_MotionPlannerOutput* plannerOutput,
                                              const HYD_ExecutionReference* executionReference) {
    HYD_SegmentCompletionContext completionContext;
    HYD_BOOL segmentCompleted;
    HYD_BOOL recipeFinished;
    HYD_SegmentSource completedSegmentSource;

    if (fb->_isDecelerating &&
        fabs(plannerOutput->targetVelocity) < HYD_THRESH_DECEL_TARGET_VEL_DONE) {
        completedSegmentSource = fb->_activeSegmentSource;
        if (completedSegmentSource == HYD_SEGMENT_SOURCE_DIRECT &&
            fb->_directPendingValid) {
            HYD_RecordDirectExecutionCompleted(fb);
            (void)HYD_StartPendingDirectSlot(fb, fb->AXIS_REF.timestamp, false);
            return true;
        }
        if (completedSegmentSource == HYD_SEGMENT_SOURCE_DIRECT) {
            HYD_RecordDirectExecutionCompleted(fb);
        }
        recipeFinished = (completedSegmentSource == HYD_SEGMENT_SOURCE_DIRECT) ||
            (fb->STATE.currentSegmentIndex + 1U >= fb->RECIPE_SIZE);
        HYD_SafetyStateManager_ApplyIdleState(fb, recipeFinished, true);
        HYD_StateReporter_SetSegmentSource(fb, completedSegmentSource);
        HYD_StateReporter_RecordDiagnosticEvent(fb, fb->AXIS_REF.timestamp, segment, executionReference);
        return true;
    }

    completionContext.segment = segment;
    completionContext.axisRef = &fb->AXIS_REF;
    completionContext.references = executionReference;
    completionContext.lastActiveDirection = fb->_lastActiveDirection;
    completionContext.timestamp = HYD_GetCurrentSegmentTime(fb);
    completionContext.candidateStartTime = &fb->_completionCandidateStartTime;
    completionContext.candidateActive = &fb->_completionCandidateActive;
    segmentCompleted = HYD_SegmentCompletion_CheckWithContext(&completionContext);
    if (!segmentCompleted) {
        return false;
    }

    if (!fb->_isDecelerating &&
        segment->mode == HYD_MODE_SPEED_RAMP &&
        segment->endCondition != HYD_END_POSITION) {
        fb->_isDecelerating = true;
        fb->_decelStartTime = HYD_GetCurrentSegmentTime(fb);
        fb->_simDecelStartTick = fb->_simTick;
        fb->_decelStartVel = fabs(plannerOutput->targetVelocity);
        return false;   /* continue execution to let deceleration take effect */
    }

    completedSegmentSource = fb->_activeSegmentSource;
    if (completedSegmentSource == HYD_SEGMENT_SOURCE_DIRECT &&
        fb->_directOwnerKind == HYD_DIRECT_CMD_MOVE_CONTINUOUS_ABSOLUTE &&
        fb->_directContinuousAbsolute.valid &&
        fb->_directContinuousAbsolute.phase == HYD_CONTABS_PHASE_STOPPING) {
        fb->_directContinuousAbsolute.positionReachedLatched = true;
        fb->_directContinuousAbsolute.inEndVelocityLatched = true;
        fb->_directSessionState = HYD_DIRECT_SESSION_DONE;
    }
    if (completedSegmentSource == HYD_SEGMENT_SOURCE_DIRECT &&
        fb->_directPendingValid) {
        HYD_RecordDirectExecutionCompleted(fb);
        (void)HYD_StartPendingDirectSlot(fb, fb->AXIS_REF.timestamp, false);
        return true;
    }
    if (completedSegmentSource == HYD_SEGMENT_SOURCE_DIRECT) {
        HYD_RecordDirectExecutionCompleted(fb);
    }
    recipeFinished = (completedSegmentSource == HYD_SEGMENT_SOURCE_DIRECT) ||
        (fb->STATE.currentSegmentIndex + 1U >= fb->RECIPE_SIZE);
    HYD_SafetyStateManager_ApplyIdleState(fb, recipeFinished, true);
    HYD_StateReporter_SetSegmentSource(fb, completedSegmentSource);
    HYD_StateReporter_RecordDiagnosticEvent(fb, fb->AXIS_REF.timestamp, segment, executionReference);
    return true;
}

static HYD_BOOL HYD_RequestStartCommand(HYD_MotionControlFB* fb,
                                        size_t segmentIndex,
                                        HYD_TIME timestamp) {
    HYD_DiagnosticCode code = HYD_DIAG_CODE_NONE;
    HYD_FbState effectiveState;

    if (fb == NULL) {
        return false;
    }

    if (fb->STATE.faultActive) {
        return false;
    }

    effectiveState = HYD_MotionValidator_ResolveEffectiveFbState(fb);
    if (!HYD_IsCommandAllowedInState(HYD_CMD_START, effectiveState)) {
        HYD_ReportCommandNotAllowed(fb,
                                    HYD_CMD_START,
                                    effectiveState,
                                    timestamp,
                                    (HYD_UINT)segmentIndex,
                                    &fb->STATE.references);
        return false;
    }

    if (!HYD_MotionValidator_ValidateStartRequest(fb, segmentIndex, &code)) {
        HYD_StateReporter_ReportDiagnostic(fb,
                           code,
                           HYD_DIAG_SEVERITY_WARNING,
                           timestamp,
                           HYD_ResolveStartSourceSegment(fb, segmentIndex, NULL, NULL),
                           NULL);
        return false;
    }

    return HYD_RequestCommandQueue(fb,
                                   HYD_CMD_START,
                                   (HYD_UINT)segmentIndex,
                                   timestamp,
                                   &fb->STATE.references);
}

static HYD_BOOL HYD_RequestHoldCommand(HYD_MotionControlFB* fb,
                                       HYD_TIME timestamp) {
    if (fb == NULL || fb->STATE.faultActive) {
        return false;
    }

    return HYD_RequestCommandQueue(fb,
                                   HYD_CMD_HOLD,
                                   0U,
                                   timestamp,
                                   &fb->STATE.references);
}

static HYD_BOOL HYD_RequestStopCommand(HYD_MotionControlFB* fb,
                                       HYD_TIME timestamp,
                                       HYD_REAL deceleration) {
    if (fb == NULL || fb->STATE.faultActive ||
        !HYD_IsValidMotionTimeMs(deceleration)) {
        return false;
    }

    if (!HYD_RequestCommandQueue(fb, HYD_CMD_STOP, 0U, timestamp, &fb->STATE.references)) {
        return false;
    }
    fb->_stopDeceleration = HYD_NormalizeMotionTimeMs(deceleration);
    return true;
}

static HYD_BOOL HYD_RequestResumeCommand(HYD_MotionControlFB* fb,
                                         HYD_TIME timestamp) {
    if (fb == NULL || fb->STATE.faultActive) {
        return false;
    }

    return HYD_RequestCommandQueue(fb,
                                   HYD_CMD_RESUME,
                                   0U,
                                   timestamp,
                                   &fb->STATE.references);
}

static HYD_BOOL HYD_RequestAbortCommand(HYD_MotionControlFB* fb,
                                        HYD_TIME timestamp) {
    HYD_FbState effectiveState;

    if (fb == NULL) {
        return false;
    }

    effectiveState = HYD_MotionValidator_ResolveEffectiveFbState(fb);
    if (!HYD_IsCommandAllowedInState(HYD_CMD_ABORT, effectiveState)) {
        HYD_ReportCommandNotAllowed(fb,
                                    HYD_CMD_ABORT,
                                    effectiveState,
                                    timestamp,
                                    0U,
                                    &fb->STATE.references);
        return false;
    }

    HYD_ClearStartCommandInput(fb);
    return HYD_RequestCommandQueue(fb,
                                   HYD_CMD_ABORT,
                                   0U,
                                   timestamp,
                                   &fb->STATE.references);
}

static void HYD_MotionControlFB_SampleCommands(HYD_MotionControlFB* fb) {
    HYD_BOOL startSignal;
    HYD_BOOL startEdge;
    HYD_UINT startSegmentIndex;

    if (fb == NULL) {
        return;
    }

    startSignal = fb->START_SEGMENT;
    startSegmentIndex = fb->START_SEGMENT_INDEX;
    startEdge = startSignal && !fb->_startSegmentSignalPrev;
    fb->_startSegmentSignalPrev = startSignal;
    HYD_ClearStartCommandInput(fb);

    if (startEdge) {
        (void)HYD_RequestStartCommand(fb, startSegmentIndex, fb->AXIS_REF.timestamp);
    }
}

void HYD_MotionControlFB_Init(HYD_MotionControlFB* fb) {
    if (fb == NULL) {
        return;
    }

    memset(fb, 0, sizeof(*fb));
    fb->_lastFeedbackTimestamp = -1.0;  /* sentinel: not yet valid */
    fb->_simulationCycleTime = (HYD_TIME)HYD_DEFAULT_SIM_CYCLE_TIME;
    fb->_useFixedCycleTime = false;
    fb->_lastActiveDirection = HYD_DIRECTION_POSITIVE;  /* 静止轴默认正向 */
    fb->mechanismType = (HYD_UINT8)HYD_MECHANISM_DIRECT;
    fb->mechanismSlot = HYD_TOGGLE_SLOT_NONE;
    fb->STATE.mechanismType = (HYD_UINT8)HYD_MECHANISM_DIRECT;
    fb->STATE.actuatorDirection = HYD_DIRECTION_HOLD;
    fb->USE_RECIPE = false;
    fb->FB_STATE = HYD_FB_STATE_IDLE;
    fb->STATE.currentSegmentIndex = HYD_MAX_SEGMENTS;
    fb->_activeSegmentSource = HYD_SEGMENT_SOURCE_NONE;
    HYD_StateReporter_SetPlannedDirection(fb, HYD_DIRECTION_HOLD);
    HYD_StateReporter_SetSegmentSource(fb, HYD_SEGMENT_SOURCE_NONE);
    HYD_StateReporter_SetStatus(fb, HYD_STATUS_IDLE);
    HYD_StateReporter_SetFault(fb, false);
    HYD_StateReporter_ClearSegmentTag(fb);
    HYD_StateReporter_ResetDiagnosticRetention(fb);
    HYD_RampController_Init(&fb->_rampController, 0.0, 0.0);
    memset(&fb->_plannerState, 0, sizeof(fb->_plannerState));
    HYD_PressureController_ClearState(&fb->_pressureController);
    HYD_ClearPendingCommand(fb);
    HYD_ClearDirectPendingSlot(fb);
    HYD_StateReporter_RefreshStandardOutputs(fb);

    /* Initialize diagnostic criteria layer */
    HYD_ErrorMonitor_Init(&fb->_errorMonitor);
    HYD_DiagnosticCriteria_CreateDefaultPressureCriteria(&fb->_pressureCriteria);
    HYD_DiagnosticCriteria_InitState(&fb->_pressureCriteriaState);
    /* Pressure ceiling criteria mirrors _pressureCriteria but uses a shorter
     * debounce + faster fault escalation, since ceiling violations are
     * already "above the safe envelope" and should react more promptly. */
    HYD_DiagnosticCriteria_CreateDefaultPressureCriteria(&fb->_pressureCeilingCriteria);
    fb->_pressureCeilingCriteria.debounceTime = HYD_THRESH_PRESSURE_CEILING_DEBOUNCE_S;          /* 50 ms — react faster than normal pressure deviation */
    fb->_pressureCeilingCriteria.startupSuppressTime = HYD_THRESH_PRESSURE_CEILING_STARTUP_SUPPRESS_S;
    fb->_pressureCeilingCriteria.enableStartupSuppress = true;
    fb->_pressureCeilingCriteria.faultEscalationTime = HYD_THRESH_PRESSURE_CEILING_FAULT_ESCALATION_S;   /* 300 ms above ceiling -> escalate to FAULT/STOP */
    fb->_pressureCeilingCriteria.protectionAction = HYD_PROTECTION_ACTION_DERATE;
    fb->_pressureCeilingCriteria.diagnosticCode = HYD_DIAG_CODE_PRESSURE_CEILING_EXCEEDED;
    fb->_pressureCeilingCriteria.faultCode = HYD_DIAG_CODE_PRESSURE_CEILING_VIOLATED;
    HYD_DiagnosticCriteria_InitState(&fb->_pressureCeilingCriteriaState);
    HYD_DiagnosticCriteria_CreateDefaultFlowCriteria(&fb->_flowCriteria);
    HYD_DiagnosticCriteria_InitState(&fb->_flowCriteriaState);
    HYD_DiagnosticCriteria_CreateDefaultVelocityCriteria(&fb->_velocityCriteria);
    HYD_DiagnosticCriteria_InitState(&fb->_velocityCriteriaState);
    HYD_DiagnosticCriteria_CreateDefaultPositionCriteria(&fb->_positionCriteria);
    HYD_DiagnosticCriteria_InitState(&fb->_positionCriteriaState);
    HYD_DiagnosticCriteria_CreateDefaultTimeoutCriteria(&fb->_timeoutCriteria);
    HYD_DiagnosticCriteria_InitState(&fb->_timeoutCriteriaState);
    fb->_isSwitchPhase = false;
    fb->_switchSuppressEndTime = 0.0;

    /* Set parameter defaults (matching previous hardcoded values in motion_interface.c) */
    fb->_params.positionTolerance = 0.0001f;
    fb->_params.velocityTolerance = 0.0f; // default diabled, igore velocity deviation alarm
    fb->_params.flowTolerance = 0.0f;// default diabled
    fb->_params.pressureTolerance = 0.0f;
    fb->_params.timeoutLimit = 0.0f; // default diabled, since not all recipes may have a meaningful timeout condition
    fb->_params.velocityToFlowGain = 0.2f;
    fb->_params.maxVelocity = 100.0f;
    fb->_params.maxAcceleration = 500.0f;
    fb->_params.maxDeceleration = 500.0f;
    fb->_params.maxFlow = 90.0f; // 1800/20=90L/min
    fb->_params.pressureRampRate = HYD_DEFAULT_PRESSURE_TIME_MS;
    fb->_params.pressureKp = 0.55f;
    fb->_params.pressureKpHigh = 0.0f;
    fb->_params.pressureGainBand = 0.2f;
    fb->_params.pressureKi = 0.08f;
    fb->_params.pressureKd = 0.01f;
    fb->_params.pressureIntegralLimit = 10.0f;
    fb->_params.pressureDeadband = 0.005f; //0.0001f;
    fb->_params.pressureFilterAlpha = 1.0f;
    fb->_params.pressureDerivativeFilterAlpha = 0.5f;
    fb->_params.velocityKp = 0.0f;
    fb->_params.velocityDeadband = 0.0f;
    fb->_params.velocityCorrectionLimit = 0.0f;
    fb->_params.flowToPumpSpeedGain = 20.0f;
    fb->_params.pumpSpeedLimit = 1800.0f;
    fb->_params.pressureControllerType = (HYD_REAL)HYD_PRESSURE_CONTROLLER_PI;
    fb->_params.defaultTargetFlow = 0.0f; // 5.0;
    fb->_params.useSimulation = false;
    fb->_params.ksysBarPerRpm = 0.0f;
    fb->_params.responseDelayMs = HYD_DEFAULT_HYDRAULIC_RESPONSE_DELAY_MS;
    fb->_params.zeroEndSettleVelocity = 0.0f;
    fb->_params.kqBarPerSecRpm = 0.0f;
    fb->_params.pressureBrakeTimeMs = 0.0f;
    fb->_params.pumpRippleOrder = 0.0f;
    fb->_params.pressureLimitKp = 0.0f;
    fb->_params.pressureLimitKi = 0.0f;
    fb->_params.pressureReliefSpeedRpm = 0.0f;
    fb->_params.pressureNotchHz = 0.0f;
    fb->_params.pressurePushMinBar = 0.0f;
    fb->_params.pressureMotionMinVel = 0.0f;
    fb->_params.pressureLimitBrakeBar = 0.0f;
    fb->_params.pressureLimitKq = 0.0f;
    fb->_params.pressureFlowRiseTimeMs = 0.0f;
    fb->_params.stopReferenceVelocity = 0.0f;

    /* Legacy defaults — used when pumpConfig/cylinderConfig are not configured.
     * pumpConfig and cylinderConfig are zero after memset — inactive by default. */
    fb->FLOW_TO_PUMP_SPEED_GAIN = fb->_params.flowToPumpSpeedGain;
    fb->PUMP_SPEED_LIMIT = fb->_params.pumpSpeedLimit;
    fb->_useSimulation = fb->_params.useSimulation;
    fb->_configuredUseRecipe = false;
    fb->_directOwnerKind = HYD_DIRECT_CMD_NONE;
    fb->_directSessionState = HYD_DIRECT_SESSION_IDLE;
    fb->_directOwnerTicket = 0U;
    memset(&fb->_directCompletedTicket, 0, sizeof(fb->_directCompletedTicket));
    memset(fb->_directPreemptedTickets, 0, sizeof(fb->_directPreemptedTickets));
    fb->_directPreemptedCount = 0U;
    HYD_ClearContinuousAbsoluteContext(&fb->_directContinuousAbsolute);
    fb->_isStopping = false;
    fb->_stopStartTime = 0.0;
    fb->_simStopStartTick = 0U;
    fb->_stopStartVel = 0.0;
    fb->_stopDeceleration = 0.0;
    fb->_stopRampLatched = false;
    fb->_stopRampSeconds = 0.0f;
    fb->_simTick = 0U;
    fb->_simLastFeedbackTick = 0U;
    fb->_simSegmentStartTick = 0U;
    fb->_simDecelStartTick = 0U;
    fb->_simHoldStartTick = 0U;
    fb->_simCompletionCandidateStartTick = 0U;
    fb->PRESSURE_LIMIT = 250.0f;
}

void HYD_MotionControlFB_SoftReset(HYD_MotionControlFB* fb) {
    /* Persistent fields saved across soft reset */
    HYD_MotionSegment savedRecipe[HYD_MAX_SEGMENTS];
    HYD_UINT savedRecipeSize;
    HYD_MotionSegment savedDirectSegment;
    HYD_BOOL savedDirectSegmentValid;
    HYD_REAL savedPressureLimit;
    HYD_PumpConfig savedPumpConfig;
    HYD_CylinderConfig savedCylinderConfig;
    HYD_BOOL savedConfiguredUseRecipe;
    HYD_BOOL savedUseSimulation;
    HYD_TIME savedSimulationCycleTime;
    HYD_BOOL savedUseFixedCycleTime;
    HYD_MotionFBParams savedParams;
    HYD_DiagnosticCriteria savedPressureCriteria;
    HYD_DiagnosticCriteria savedPressureCeilingCriteria;
    HYD_DiagnosticCriteria savedFlowCriteria;
    HYD_DiagnosticCriteria savedVelocityCriteria;
    HYD_DiagnosticCriteria savedPositionCriteria;
    HYD_MotionDirection savedLastActiveDirection;
    HYD_UINT8 savedMechanismType;
    HYD_UINT8 savedMechanismSlot;
    HYD_UINT16 savedMechanismConfigVersion;
    uint32_t savedExecutionId;

    if (fb == NULL) {
        return;
    }

    /* 1. Save persistent configuration */
    (void)memcpy(savedRecipe, fb->RECIPE, sizeof(savedRecipe));
    savedRecipeSize = fb->RECIPE_SIZE;
    savedDirectSegment = fb->DIRECT_SEGMENT;
    savedDirectSegmentValid = fb->DIRECT_SEGMENT_VALID;
    savedPressureLimit = fb->PRESSURE_LIMIT;
    savedPumpConfig = fb->pumpConfig;
    savedCylinderConfig = fb->cylinderConfig;
    savedConfiguredUseRecipe = fb->_configuredUseRecipe;
    savedUseSimulation = fb->_useSimulation;
    savedSimulationCycleTime = fb->_simulationCycleTime;
    savedUseFixedCycleTime = fb->_useFixedCycleTime;
    savedParams = fb->_params;
    savedParams.flowToPumpSpeedGain = fb->FLOW_TO_PUMP_SPEED_GAIN;
    savedParams.pumpSpeedLimit = fb->PUMP_SPEED_LIMIT;
    savedPressureCriteria = fb->_pressureCriteria;
    savedPressureCeilingCriteria = fb->_pressureCeilingCriteria;
    savedFlowCriteria = fb->_flowCriteria;
    savedVelocityCriteria = fb->_velocityCriteria;
    savedPositionCriteria = fb->_positionCriteria;
    savedLastActiveDirection = fb->_lastActiveDirection;
    savedMechanismType = fb->mechanismType;
    savedMechanismSlot = fb->mechanismSlot;
    savedMechanismConfigVersion = fb->STATE.mechanismConfigVersion;
    savedExecutionId = fb->_executionId;

    /* 2. Full memset to clear all runtime state cleanly */
    (void)memset(fb, 0, sizeof(*fb));
    fb->_lastFeedbackTimestamp = -1.0;  /* sentinel: not yet valid */
    fb->_executionId = savedExecutionId;
    fb->_simulationCycleTime = savedSimulationCycleTime;
    fb->_useFixedCycleTime = savedUseFixedCycleTime;
    fb->_lastActiveDirection = savedLastActiveDirection;  /* 保留方向记忆 */
    fb->mechanismType = savedMechanismType;
    fb->mechanismSlot = savedMechanismSlot;

    /* 3. Restore persistent configuration */
    (void)memcpy(fb->RECIPE, savedRecipe, sizeof(fb->RECIPE));
    fb->RECIPE_SIZE = savedRecipeSize;
    fb->DIRECT_SEGMENT = savedDirectSegment;
    fb->DIRECT_SEGMENT_VALID = savedDirectSegmentValid;
    fb->PRESSURE_LIMIT = savedPressureLimit;
    fb->pumpConfig = savedPumpConfig;
    fb->cylinderConfig = savedCylinderConfig;
    fb->USE_RECIPE = savedConfiguredUseRecipe;
    fb->_params = savedParams;
    fb->FLOW_TO_PUMP_SPEED_GAIN = savedParams.flowToPumpSpeedGain;
    fb->PUMP_SPEED_LIMIT = savedParams.pumpSpeedLimit;
    fb->_useSimulation = savedUseSimulation;
    fb->_configuredUseRecipe = savedConfiguredUseRecipe;
    fb->_pressureCriteria = savedPressureCriteria;
    fb->_pressureCeilingCriteria = savedPressureCeilingCriteria;
    fb->_flowCriteria = savedFlowCriteria;
    fb->_velocityCriteria = savedVelocityCriteria;
    fb->_positionCriteria = savedPositionCriteria;
    fb->STATE.mechanismType = savedMechanismType;
    fb->STATE.actuatorDirection = HYD_DIRECTION_HOLD;
    fb->STATE.mechanismConfigVersion = savedMechanismConfigVersion;
    fb->_directOwnerKind = HYD_DIRECT_CMD_NONE;
    fb->_directSessionState = HYD_DIRECT_SESSION_IDLE;
    fb->_directOwnerTicket = 0U;
    memset(&fb->_directCompletedTicket, 0, sizeof(fb->_directCompletedTicket));
    memset(fb->_directPreemptedTickets, 0, sizeof(fb->_directPreemptedTickets));
    fb->_directPreemptedCount = 0U;
    HYD_ClearContinuousAbsoluteContext(&fb->_directContinuousAbsolute);
    fb->_isStopping = false;
    fb->_stopStartTime = 0.0;
    fb->_simStopStartTick = 0U;
    fb->_stopStartVel = 0.0;
    fb->_stopDeceleration = 0.0;
    fb->_stopRampLatched = false;
    fb->_stopRampSeconds = 0.0f;
    fb->_simTick = 0U;
    fb->_simLastFeedbackTick = 0U;
    fb->_simSegmentStartTick = 0U;
    fb->_simDecelStartTick = 0U;
    fb->_simHoldStartTick = 0U;
    fb->_simCompletionCandidateStartTick = 0U;

    /* 4. Reinitialize framework-level state (same as Init) */
    fb->_activeSegmentSource = HYD_SEGMENT_SOURCE_NONE;
    HYD_StateReporter_SetPlannedDirection(fb, HYD_DIRECTION_HOLD);
    HYD_StateReporter_SetSegmentSource(fb, HYD_SEGMENT_SOURCE_NONE);
    HYD_StateReporter_SetFault(fb, false);
    HYD_StateReporter_ClearSegmentTag(fb);
    HYD_StateReporter_ResetDiagnosticRetention(fb);
    HYD_RampController_Init(&fb->_rampController, 0.0, 0.0);
    memset(&fb->_plannerState, 0, sizeof(fb->_plannerState));
    HYD_PressureController_ClearState(&fb->_pressureController);
    HYD_ClearPendingCommand(fb);
    HYD_ClearDirectPendingSlot(fb);

    /* 5. Reinitialize diagnostic criteria states (but keep the criteria configs) */
    HYD_ErrorMonitor_Init(&fb->_errorMonitor);
    HYD_DiagnosticCriteria_InitState(&fb->_pressureCriteriaState);
    HYD_DiagnosticCriteria_InitState(&fb->_pressureCeilingCriteriaState);
    HYD_DiagnosticCriteria_InitState(&fb->_flowCriteriaState);
    HYD_DiagnosticCriteria_InitState(&fb->_velocityCriteriaState);
    HYD_DiagnosticCriteria_InitState(&fb->_positionCriteriaState);
    HYD_DiagnosticCriteria_InitState(&fb->_timeoutCriteriaState);
    fb->_isSwitchPhase = false;
    fb->_switchSuppressEndTime = 0.0;

    /* 6. Set state to READY (if recipe or direct segment is loaded) or IDLE */
    HYD_ResetReadyContextPreview(fb);
    HYD_StateReporter_SetIdleState(fb, false, false);
    HYD_StateReporter_RefreshStandardOutputs(fb);
}

HYD_BOOL HYD_MotionControlFB_LoadRecipe(HYD_MotionControlFB* fb,
                                        const HYD_MotionSegment* recipe,
                                        size_t recipeSize) {
    HYD_DiagnosticCode code = HYD_DIAG_CODE_NONE;

    if (fb == NULL) {
        return false;
    }

    if (!HYD_RecipeValidator_ValidateRecipe(recipe, recipeSize, &code)) {
        memset(fb->RECIPE, 0, sizeof(fb->RECIPE));
        fb->RECIPE_SIZE = 0U;
        HYD_PrepareRecipeLoadState(fb);
        HYD_StateReporter_ReportDiagnostic(fb,
                           code,
                           HYD_DIAG_SEVERITY_WARNING,
                           fb->AXIS_REF.timestamp,
                           NULL,
                           NULL);
        return false;
    }

    memset(fb->RECIPE, 0, sizeof(fb->RECIPE));
    memcpy(fb->RECIPE, recipe, recipeSize * sizeof(HYD_MotionSegment));
    for (size_t index = 0U; index < recipeSize; ++index) {
        HYD_NormalizeMotionSegmentTimes(&fb->RECIPE[index]);
    }
    fb->RECIPE_SIZE = recipeSize;
    HYD_PrepareRecipeLoadState(fb);
    HYD_StateReporter_ClearCurrentDiagnostic(fb);
    return true;
}

HYD_BOOL HYD_MotionControlFB_LoadDirectSegment(HYD_MotionControlFB* fb,
                                              const HYD_MotionSegment* segment) {
    HYD_DiagnosticCode code = HYD_DIAG_CODE_NONE;

    if (fb == NULL) {
        return false;
    }

    if (!HYD_RecipeValidator_ValidateSegment(segment,
                                             HYD_MAX_SEGMENTS,
                                             &code,
                                             &fb->cylinderConfig)) {
        memset(&fb->DIRECT_SEGMENT, 0, sizeof(fb->DIRECT_SEGMENT));
        fb->DIRECT_SEGMENT_VALID = false;
        if (!fb->STATE.active && fb->FB_STATE != HYD_FB_STATE_HOLD && !fb->STATE.finished && !fb->SEGMENT_COMPLETED) {
            HYD_ResetReadyContextPreview(fb);
            HYD_StateReporter_SetIdleState(fb, false, false);
            HYD_StateReporter_SetSegmentSource(fb, HYD_SEGMENT_SOURCE_NONE);
            HYD_StateReporter_ClearSegmentTag(fb);
        }
        HYD_StateReporter_ReportDiagnostic(fb,
                           code,
                           HYD_DIAG_SEVERITY_WARNING,
                           fb->AXIS_REF.timestamp,
                           NULL,
                           NULL);
        return false;
    }

    fb->DIRECT_SEGMENT = *segment;
    HYD_NormalizeMotionSegmentTimes(&fb->DIRECT_SEGMENT);
    fb->DIRECT_SEGMENT_VALID = true;
    if (!fb->STATE.active && fb->FB_STATE != HYD_FB_STATE_HOLD && !fb->STATE.finished && !fb->SEGMENT_COMPLETED) {
        HYD_ResetReadyContextPreview(fb);
        HYD_StateReporter_SetIdleState(fb, false, false);
    }
    HYD_StateReporter_ClearCurrentDiagnostic(fb);
    return true;
}

HYD_DirectStartResult HYD_MotionControlFB_StartDirectCommand(HYD_MotionControlFB* fb,
                                                             HYD_DirectCommandKind kind,
                                                             const HYD_MotionSegment* segment,
                                                             const HYD_ContinuousAbsoluteContext* continuousAbsolute,
                                                             HYD_BufferMode bufferMode,
                                                             HYD_TIME timestamp) {
    HYD_DiagnosticCode code = HYD_DIAG_CODE_NONE;
    HYD_DirectContinuityState continuityState;
    HYD_BOOL savedUseRecipe;
    HYD_BOOL activeDirect;
    HYD_BOOL preserveContinuity;
    HYD_BOOL preserveContinuousAbsolute;
    HYD_BOOL preserveModeHandover;
    HYD_BOOL preserveMotionHandover;
    HYD_BOOL shouldAbort;
    HYD_REAL positionTolerance;
    HYD_REAL referencePosition;

    if (fb == NULL || segment == NULL) {
        return HYD_DIRECT_START_REJECTED;
    }

    if (!HYD_RecipeValidator_ValidateSegment(segment, HYD_MAX_SEGMENTS, &code, &fb->cylinderConfig)) {
        HYD_StateReporter_ReportDiagnostic(fb,
                                           code,
                                           HYD_DIAG_SEVERITY_WARNING,
                                           timestamp,
                                           NULL,
                                           NULL);
        return HYD_DIRECT_START_REJECTED;
    }

    if (segment->mode == HYD_MODE_PRESSURE_CLOSED_LOOP &&
        HYD_MotionControlFB_GetPressureModeMaxFlow(fb) <= 0.0f) {
        HYD_ReportDirectCommandDiagnostic(fb, segment,
                                          HYD_DIAG_CODE_RUNTIME_CONFIG_INVALID,
                                          timestamp);
        return HYD_DIRECT_START_REJECTED;
    }

    if (fb->_isStopping && bufferMode != HYD_BUFFER_MODE_ABORT) {
        HYD_StateReporter_ReportDiagnostic(fb,
                                           HYD_DIAG_CODE_COMMAND_NOT_ALLOWED,
                                           HYD_DIAG_SEVERITY_WARNING,
                                           timestamp,
                                           fb->_activeSegmentValid ? &fb->_activeSegment : NULL,
                                           &fb->STATE.references);
        return HYD_DIRECT_START_REJECTED;
    }

    activeDirect = fb->STATE.active &&
                   fb->_activeSegmentValid &&
                   fb->_activeSegmentSource == HYD_SEGMENT_SOURCE_DIRECT;
    preserveContinuousAbsolute = activeDirect &&
                                 kind == HYD_DIRECT_CMD_MOVE_CONTINUOUS_ABSOLUTE &&
                                 fb->_directOwnerKind == HYD_DIRECT_CMD_MOVE_CONTINUOUS_ABSOLUTE &&
                                 continuousAbsolute != NULL &&
                                 continuousAbsolute->valid;
    preserveModeHandover = activeDirect &&
                           HYD_IsPumpContinuityMode(fb->_activeSegment.mode) &&
                           HYD_IsPumpContinuityMode(segment->mode) &&
                           fb->_activeSegment.mode != segment->mode &&
                           HYD_DirectHandoverDirectionsCompatible(fb, segment);
    preserveMotionHandover = activeDirect &&
        HYD_IsPlannerMotionMode(fb->_activeSegment.mode) &&
        HYD_IsPlannerMotionMode(segment->mode);
    preserveContinuity = preserveContinuousAbsolute || preserveModeHandover ||
                         preserveMotionHandover;
    shouldAbort = (bufferMode == HYD_BUFFER_MODE_ABORT &&
                   (fb->STATE.active || HYD_MotionControlFB_IsBusy(fb))) ||
                  (activeDirect &&
                   (HYD_IsSegmentEndlessForBuffering(&fb->_activeSegment) ||
                    fb->_directOwnerKind == HYD_DIRECT_CMD_MOVE_CONTINUOUS_ABSOLUTE));
    positionTolerance = HYD_Segment_GetPositionTolerance(segment);
    referencePosition = fb->AXIS_REF.position;
    if (kind == HYD_DIRECT_CMD_MOVE_CONTINUOUS_ABSOLUTE && activeDirect &&
        fb->_directOwnerKind == HYD_DIRECT_CMD_MOVE_CONTINUOUS_ABSOLUTE) {
        /* A continuous-absolute handover follows the previous logical target.
         * This avoids rejecting a valid reverse command when sensor feedback
         * is still one PLC scan behind the completed approach position. */
        referencePosition = HYD_ResolveDirectCommandLogicalStartPosition(fb);
    }

    if (bufferMode != HYD_BUFFER_MODE_ABORT && fb->_directPendingValid) {
        HYD_ReportDirectCommandDiagnostic(fb,
                                          fb->_activeSegmentValid ? &fb->_activeSegment : segment,
                                          HYD_DIAG_CODE_BUFFER_FULL,
                                          timestamp);
        return HYD_DIRECT_START_REJECTED;
    }

    if (shouldAbort) {
        memset(&continuityState, 0, sizeof(continuityState));
        if (preserveContinuity) {
            HYD_CaptureDirectContinuityState(
                fb, &continuityState,
                fb->_activeSegment.mode == HYD_MODE_PRESSURE_CLOSED_LOOP ||
                    segment->mode == HYD_MODE_PRESSURE_CLOSED_LOOP);
        }
        if (HYD_DirectCommandNeedsPositionDirectionCheck(segment) &&
            !HYD_IsForcedDirectionTargetCompatible(segment->direction,
                                                   segment->targetPosition,
                                                   referencePosition,
                                                   positionTolerance)) {
            HYD_ReportDirectCommandDiagnostic(fb,
                                              segment,
                                              HYD_DIAG_CODE_COMMAND_NOT_ALLOWED,
                                              timestamp);
            return HYD_DIRECT_START_REJECTED;
        }

        if (activeDirect) {
            HYD_RecordPreemptedDirectTicket(fb,
                                            fb->_directOwnerTicket,
                                            fb->_directOwnerKind);
        }
        HYD_DiscardPendingDirectSlot(fb);
        fb->DIRECT_SEGMENT = *segment;
        fb->DIRECT_SEGMENT_VALID = true;
        savedUseRecipe = fb->USE_RECIPE;
        fb->USE_RECIPE = false;
        if (activeDirect || fb->STATE.active || HYD_MotionControlFB_IsBusy(fb)) {
            HYD_AbortNow(fb, timestamp);
        }
        if (!HYD_BeginSegment(
                fb,
                0U,
                timestamp,
                (kind == HYD_DIRECT_CMD_MOVE_CONTINUOUS_ABSOLUTE && activeDirect)
                    ? &referencePosition
                    : NULL)) {
            fb->USE_RECIPE = savedUseRecipe;
            return HYD_DIRECT_START_REJECTED;
        }
        fb->_directOwnerKind = kind;
        HYD_CopyContinuousAbsoluteContext(&fb->_directContinuousAbsolute,
                                          continuousAbsolute);
        fb->_directContinuousAbsolute.ownerTicket = fb->_directOwnerTicket;
        if (preserveContinuity) {
            HYD_RestoreDirectContinuityState(fb, &continuityState);
        }
        if (preserveModeHandover) {
            if (!HYD_PrimeSegmentControllers(
                    fb, &fb->_activeSegment, timestamp, true)) {
                fb->USE_RECIPE = savedUseRecipe;
                return HYD_DIRECT_START_REJECTED;
            }
            HYD_RestoreDirectContinuityState(fb, &continuityState);
        }
        /* crossing 求值须读取恢复后的 planner state（携带的前置段加速锚定）；
         * 若 PrimeSegmentControllers 失败提前 REJECTED，命令未启动，
         * crossingVelocity 无人消费。 */
        if (kind == HYD_DIRECT_CMD_MOVE_CONTINUOUS_ABSOLUTE &&
            fb->_directContinuousAbsolute.valid) {
            fb->_directContinuousAbsolute.crossingVelocity =
                HYD_ResolveContinuousAbsoluteCrossingVelocity(fb,
                                                              &fb->_directContinuousAbsolute,
                                                              &fb->_activeSegment);
            HYD_AnchorContinuousAbsoluteFlowRamp(fb, &fb->_directContinuousAbsolute,
                                                 &fb->_activeSegment);
        }
        fb->USE_RECIPE = savedUseRecipe;
        return HYD_DIRECT_START_STARTED;
    }

    if (bufferMode != HYD_BUFFER_MODE_ABORT &&
        (activeDirect || fb->STATE.active || HYD_MotionControlFB_IsBusy(fb))) {
        referencePosition = HYD_ResolveDirectCommandLogicalStartPosition(fb);
        if (HYD_DirectCommandNeedsPositionDirectionCheck(segment) &&
            !HYD_IsForcedDirectionTargetCompatible(segment->direction,
                                                   segment->targetPosition,
                                                   referencePosition,
                                                   positionTolerance)) {
            HYD_ReportDirectCommandDiagnostic(fb,
                                              segment,
                                              HYD_DIAG_CODE_COMMAND_NOT_ALLOWED,
                                              timestamp);
            return HYD_DIRECT_START_REJECTED;
        }
        fb->_directPendingSegment = *segment;
        fb->_directPendingKind = kind;
        HYD_CopyContinuousAbsoluteContext(&fb->_directPendingContinuousAbsolute,
                                          continuousAbsolute);
        fb->_directPendingBufferMode = bufferMode;
        fb->_directPendingValid = true;
        (void)HYD_TryCreateDirectBlendContext(fb, bufferMode, segment);
        return HYD_DIRECT_START_QUEUED;
    }

    if (HYD_DirectCommandNeedsPositionDirectionCheck(segment) &&
        !HYD_IsForcedDirectionTargetCompatible(segment->direction,
                                               segment->targetPosition,
                                               referencePosition,
                                               positionTolerance)) {
        HYD_ReportDirectCommandDiagnostic(fb,
                                          segment,
                                          HYD_DIAG_CODE_COMMAND_NOT_ALLOWED,
                                          timestamp);
        return HYD_DIRECT_START_REJECTED;
    }

    fb->DIRECT_SEGMENT = *segment;
    fb->DIRECT_SEGMENT_VALID = true;
    savedUseRecipe = fb->USE_RECIPE;
    fb->USE_RECIPE = false;
    if (!HYD_BeginSegment(fb, 0U, timestamp, NULL)) {
        fb->USE_RECIPE = savedUseRecipe;
        return HYD_DIRECT_START_REJECTED;
    }
    fb->_directOwnerKind = kind;
    HYD_CopyContinuousAbsoluteContext(&fb->_directContinuousAbsolute,
                                      continuousAbsolute);
    fb->_directContinuousAbsolute.ownerTicket = fb->_directOwnerTicket;
    if (kind == HYD_DIRECT_CMD_MOVE_CONTINUOUS_ABSOLUTE &&
        fb->_directContinuousAbsolute.valid) {
        fb->_directContinuousAbsolute.crossingVelocity =
            HYD_ResolveContinuousAbsoluteCrossingVelocity(fb,
                                                          &fb->_directContinuousAbsolute,
                                                          &fb->_activeSegment);
        HYD_AnchorContinuousAbsoluteFlowRamp(fb, &fb->_directContinuousAbsolute,
                                             &fb->_activeSegment);
    }
    fb->USE_RECIPE = savedUseRecipe;
    return HYD_DIRECT_START_STARTED;
}

void HYD_MotionControlFB_ClearDirectSegment(HYD_MotionControlFB* fb) {
    if (fb == NULL) {
        return;
    }

    memset(&fb->DIRECT_SEGMENT, 0, sizeof(fb->DIRECT_SEGMENT));
    fb->DIRECT_SEGMENT_VALID = false;
    if (!fb->STATE.active && fb->FB_STATE != HYD_FB_STATE_HOLD && !fb->STATE.finished && !fb->SEGMENT_COMPLETED) {
        HYD_ResetReadyContextPreview(fb);
        HYD_StateReporter_SetIdleState(fb, false, false);
        HYD_StateReporter_SetSegmentSource(fb, HYD_SEGMENT_SOURCE_NONE);
        HYD_StateReporter_ClearSegmentTag(fb);
    }
}

HYD_BOOL HYD_MotionControlFB_StartSegment(HYD_MotionControlFB* fb,
                                          size_t segmentIndex,
                                          HYD_TIME timestamp) {
    return HYD_RequestStartCommand(fb, segmentIndex, timestamp);
}

HYD_BOOL HYD_MotionControlFB_NextSegment(HYD_MotionControlFB* fb, HYD_TIME timestamp) {
    HYD_DiagnosticCode code = HYD_DIAG_CODE_NONE;

    if (fb == NULL) {
        return false;
    }

    if (fb->STATE.faultActive) {
        return false;
    }

    if (!HYD_ValidateNextRequest(fb, &code)) {
        HYD_StateReporter_ReportDiagnostic(fb,
                                           code,
                                           (code == HYD_DIAG_CODE_RECIPE_ALREADY_FINISHED)
                                               ? HYD_DIAG_SEVERITY_INFO
                                               : HYD_DIAG_SEVERITY_WARNING,
                                           timestamp,
                                           (fb->STATE.currentSegmentIndex < fb->RECIPE_SIZE)
                                               ? &fb->RECIPE[fb->STATE.currentSegmentIndex]
                                               : NULL,
                                           &fb->STATE.references);
        return false;
    }

    return HYD_RequestCommandQueue(fb,
                                   HYD_CMD_NEXT,
                                   0U,
                                   timestamp,
                                   &fb->STATE.references);
}

HYD_BOOL HYD_MotionControlFB_Hold(HYD_MotionControlFB* fb) {
    return HYD_RequestHoldCommand(fb, (fb != NULL) ? fb->AXIS_REF.timestamp : 0.0);
}

HYD_BOOL HYD_MotionControlFB_Resume(HYD_MotionControlFB* fb) {
    return HYD_RequestResumeCommand(fb, (fb != NULL) ? fb->AXIS_REF.timestamp : 0.0);
}

HYD_BOOL HYD_MotionControlFB_Stop(HYD_MotionControlFB* fb,
                                  HYD_TIME timestamp,
                                  HYD_REAL deceleration) {
    return HYD_RequestStopCommand(fb, timestamp, deceleration);
}

HYD_BOOL HYD_MotionControlFB_Abort(HYD_MotionControlFB* fb) {
    return HYD_RequestAbortCommand(fb, (fb != NULL) ? fb->AXIS_REF.timestamp : 0.0);
}

HYD_BOOL HYD_MotionControlFB_AcknowledgeDiagnostics(HYD_MotionControlFB* fb) {
    HYD_FbState effectiveState;

    if (fb == NULL) {
        return false;
    }

    effectiveState = HYD_MotionValidator_ResolveEffectiveFbState(fb);
    if (!HYD_IsCommandAllowedInState(HYD_CMD_ACK, effectiveState)) {
        return false;
    }

    /* Only allow acknowledge when there are no active faults to ensure
     * the operator has resolved the root cause before clearing diagnostics.
     * This safety check prevents accidental dismissal of critical faults. */
    if (fb->STATE.faultActive) {
        return false;
    }

    /* Clear both current live diagnostic and retained history only when
     * we're in a safe state (no active faults). The diagnostic code
     * field is cleared as part of this operation. */
    HYD_StateReporter_ClearCurrentDiagnostic(fb);
    HYD_StateReporter_ClearDiagnosticRetentionOnly(fb);
    return true;
}

void HYD_MotionControlFB_Cycle(HYD_MotionControlFB* fb) {
    HYD_FbCommand processedCommand;
    HYD_BOOL allowRunningExecution;

    if (fb == NULL) {
        return;
    }

    fb->SEGMENT_CHANGED = false;

    if (fb->RESET) {
        HYD_MotionControlFB_SoftReset(fb);
        return;
    }

    allowRunningExecution = HYD_MotionControlFB_ConsumePendingCommand(fb, &processedCommand);
    HYD_MotionControlFB_RunStateMachine(fb, allowRunningExecution);
    HYD_MotionControlFB_PublishOutputs(fb, processedCommand == HYD_CMD_NONE);
}

void HYD_MotionControlFB_Scan(HYD_MotionControlFB* fb) {
    HYD_MotionControlFB_SampleCommands(fb);
    HYD_MotionControlFB_Cycle(fb);
}

void HYD_MotionControlFB_Execute(HYD_MotionControlFB* fb) {
    HYD_MotionControlFB_Scan(fb);
}

HYD_BOOL HYD_MotionControlFB_ReadParameter(const HYD_MotionControlFB* fb, int paramNumber, HYD_REAL* value)
{
    if (fb == NULL || value == NULL) return false;
    if (paramNumber < 0 || paramNumber >= HYD_PARAM_COUNT) return false;
    if (paramNumber == HYD_PARAM_USE_SIMULATION) return false;

    switch ((HYD_ParameterNumber)paramNumber) {
        case HYD_PARAM_POSITION_TOLERANCE:             *value = fb->_params.positionTolerance; break;
        case HYD_PARAM_VELOCITY_TOLERANCE:             *value = fb->_params.velocityTolerance; break;
        case HYD_PARAM_FLOW_TOLERANCE:                 *value = fb->_params.flowTolerance; break;
        case HYD_PARAM_PRESSURE_TOLERANCE:             *value = fb->_params.pressureTolerance; break;
        case HYD_PARAM_TIMEOUT_LIMIT:                  *value = fb->_params.timeoutLimit; break;
        case HYD_PARAM_VELOCITY_TO_FLOW_GAIN:          *value = fb->_params.velocityToFlowGain; break;
        case HYD_PARAM_MAX_VELOCITY:                   *value = fb->_params.maxVelocity; break;
        case HYD_PARAM_MAX_ACCELERATION:               *value = fb->_params.maxAcceleration; break;
        case HYD_PARAM_MAX_DECELERATION:               *value = fb->_params.maxDeceleration; break;
        case HYD_PARAM_MAX_FLOW:                       *value = fb->_params.maxFlow; break;
        case HYD_PARAM_PRESSURE_RAMP_RATE:             *value = fb->_params.pressureRampRate; break;
        case HYD_PARAM_PRESSURE_KP:                    *value = fb->_params.pressureKp; break;
        case HYD_PARAM_PRESSURE_KP_HIGH:               *value = fb->_params.pressureKpHigh; break;
        case HYD_PARAM_PRESSURE_GAIN_BAND:             *value = fb->_params.pressureGainBand; break;
        case HYD_PARAM_PRESSURE_KI:                    *value = fb->_params.pressureKi; break;
        case HYD_PARAM_PRESSURE_KD:                    *value = fb->_params.pressureKd; break;
        case HYD_PARAM_PRESSURE_INTEGRAL_LIMIT:        *value = fb->_params.pressureIntegralLimit; break;
        case HYD_PARAM_PRESSURE_DEADBAND:              *value = fb->_params.pressureDeadband; break;
        case HYD_PARAM_PRESSURE_FILTER_ALPHA:          *value = fb->_params.pressureFilterAlpha; break;
        case HYD_PARAM_PRESSURE_DERIVATIVE_FILTER_ALPHA: *value = fb->_params.pressureDerivativeFilterAlpha; break;
        case HYD_PARAM_VELOCITY_KP:                    *value = fb->_params.velocityKp; break;
        case HYD_PARAM_VELOCITY_DEADBAND:              *value = fb->_params.velocityDeadband; break;
        case HYD_PARAM_VELOCITY_CORRECTION_LIMIT:      *value = fb->_params.velocityCorrectionLimit; break;
        case HYD_PARAM_FLOW_TO_PUMP_SPEED_GAIN:
            HYD_MotionControlFB_GetEffectivePumpConfig(fb, value, NULL);
            break;
        case HYD_PARAM_PUMP_SPEED_LIMIT:
            HYD_MotionControlFB_GetEffectivePumpConfig(fb, NULL, value);
            break;
        case HYD_PARAM_PRESSURE_CONTROLLER_TYPE:       *value = fb->_params.pressureControllerType; break;
        case HYD_PARAM_DEFAULT_TARGET_FLOW:            *value = fb->_params.defaultTargetFlow; break;
        case HYD_PARAM_PUMP_DISPLACEMENT:              *value = fb->pumpConfig.displacementMlRev; break;
        case HYD_PARAM_PUMP_VOLUMETRIC_EFF:            *value = fb->pumpConfig.volumetricEfficiency; break;
        case HYD_PARAM_PUMP_MAX_SPEED:                 *value = fb->pumpConfig.maxSpeedRpm; break;
        case HYD_PARAM_CYLINDER_AREA_EXTEND:           *value = fb->cylinderConfig.areaExtendMm2; break;
        case HYD_PARAM_CYLINDER_AREA_RETRACT:          *value = fb->cylinderConfig.areaRetractMm2; break;
        case HYD_PARAM_CYLINDER_STROKE:                *value = fb->cylinderConfig.strokeMm; break;
        case HYD_PARAM_KSYS_BAR_PER_RPM:               *value = fb->_params.ksysBarPerRpm; break;
        case HYD_PARAM_HYDRAULIC_RESPONSE_DELAY:       *value = fb->_params.responseDelayMs; break;
        case HYD_PARAM_ZERO_END_SETTLE_VELOCITY:       *value = fb->_params.zeroEndSettleVelocity; break;
        case HYD_PARAM_KQ_BAR_PER_S_RPM:               *value = fb->_params.kqBarPerSecRpm; break;
        case HYD_PARAM_PRESSURE_BRAKE_TIME:            *value = fb->_params.pressureBrakeTimeMs; break;
        case HYD_PARAM_PUMP_RIPPLE_ORDER:              *value = fb->_params.pumpRippleOrder; break;
        case HYD_PARAM_PRESSURE_LIMIT_KP:              *value = fb->_params.pressureLimitKp; break;
        case HYD_PARAM_PRESSURE_LIMIT_KI:              *value = fb->_params.pressureLimitKi; break;
        case HYD_PARAM_PRESSURE_RELIEF_SPEED:          *value = fb->_params.pressureReliefSpeedRpm; break;
        case HYD_PARAM_PRESSURE_NOTCH_HZ:              *value = fb->_params.pressureNotchHz; break;
        case HYD_PARAM_PRESSURE_PUSH_MIN_BAR:          *value = fb->_params.pressurePushMinBar; break;
        case HYD_PARAM_PRESSURE_MOTION_MIN_VEL:        *value = fb->_params.pressureMotionMinVel; break;
        case HYD_PARAM_PRESSURE_LIMIT_BRAKE_BAR:       *value = fb->_params.pressureLimitBrakeBar; break;
        case HYD_PARAM_PRESSURE_LIMIT_KQ:              *value = fb->_params.pressureLimitKq; break;
        case HYD_PARAM_PRESSURE_FLOW_RISE_TIME:        *value = fb->_params.pressureFlowRiseTimeMs; break;
        case HYD_PARAM_STOP_REFERENCE_VELOCITY:        *value = fb->_params.stopReferenceVelocity; break;
        default: return false;
    }
    return true;
}

static HYD_BOOL HYD_CanWriteIdleCalibration(const HYD_MotionControlFB *fb)
{
    return !fb->STATE.active && !fb->_isStopping && !fb->_directPendingValid &&
        fb->_pendingCommand == HYD_CMD_NONE &&
        (fb->FB_STATE == HYD_FB_STATE_IDLE || fb->FB_STATE == HYD_FB_STATE_READY ||
         fb->FB_STATE == HYD_FB_STATE_DONE || fb->FB_STATE == HYD_FB_STATE_ABORTED);
}

static HYD_BOOL HYD_WritePumpCalibration(HYD_MotionControlFB *fb,
                                        HYD_ParameterNumber parameter,
                                        HYD_REAL value)
{
    HYD_PumpConfig candidate = fb->pumpConfig;

    if (!HYD_CanWriteIdleCalibration(fb) || !isfinite(value)) {
        return false;
    }

    switch (parameter) {
        case HYD_PARAM_FLOW_TO_PUMP_SPEED_GAIN:
            if (value <= 0.0f || HYD_PumpConfig_IsValid(&fb->pumpConfig)) {
                return false;
            }
            fb->_params.flowToPumpSpeedGain = value;
            fb->FLOW_TO_PUMP_SPEED_GAIN = value;
            return true;
        case HYD_PARAM_PUMP_SPEED_LIMIT:
            if (value < 0.0f || HYD_PumpConfig_IsValid(&fb->pumpConfig)) {
                return false;
            }
            fb->_params.pumpSpeedLimit = value;
            fb->PUMP_SPEED_LIMIT = value;
            return true;
        case HYD_PARAM_PUMP_DISPLACEMENT:
            if (value <= 0.0f) {
                return false;
            }
            candidate.displacementMlRev = value;
            break;
        case HYD_PARAM_PUMP_VOLUMETRIC_EFF:
            if (value <= 0.0f || value > 1.0f) {
                return false;
            }
            candidate.volumetricEfficiency = value;
            break;
        case HYD_PARAM_PUMP_MAX_SPEED:
            if (value <= 0.0f) {
                return false;
            }
            candidate.maxSpeedRpm = value;
            break;
        default:
            return false;
    }

    if (candidate.displacementMlRev != 0.0f && candidate.volumetricEfficiency != 0.0f &&
        candidate.maxSpeedRpm != 0.0f && !HYD_PumpConfig_IsValid(&candidate)) {
        return false;
    }
    fb->pumpConfig = candidate;
    return true;
}

HYD_BOOL HYD_MotionControlFB_WriteParameter(HYD_MotionControlFB* fb, int paramNumber, HYD_REAL value)
{
    if (fb == NULL) return false;
    if (paramNumber < 0 || paramNumber >= HYD_PARAM_COUNT) return false;
    if (paramNumber == HYD_PARAM_USE_SIMULATION) return false;

    switch ((HYD_ParameterNumber)paramNumber) {
        case HYD_PARAM_POSITION_TOLERANCE:             fb->_params.positionTolerance = value; break;
        case HYD_PARAM_VELOCITY_TOLERANCE:             fb->_params.velocityTolerance = value; break;
        case HYD_PARAM_FLOW_TOLERANCE:                 fb->_params.flowTolerance = value; break;
        case HYD_PARAM_PRESSURE_TOLERANCE:             fb->_params.pressureTolerance = value; break;
        case HYD_PARAM_TIMEOUT_LIMIT:                  fb->_params.timeoutLimit = value; break;
        case HYD_PARAM_VELOCITY_TO_FLOW_GAIN:          fb->_params.velocityToFlowGain = value; break;
        case HYD_PARAM_MAX_VELOCITY:                   fb->_params.maxVelocity = value; break;
        case HYD_PARAM_MAX_ACCELERATION:               fb->_params.maxAcceleration = value; break;
        case HYD_PARAM_MAX_DECELERATION:               fb->_params.maxDeceleration = value; break;
        case HYD_PARAM_MAX_FLOW:                       fb->_params.maxFlow = value; break;
        case HYD_PARAM_PRESSURE_RAMP_RATE:             fb->_params.pressureRampRate = value; break;
        case HYD_PARAM_PRESSURE_KP:
            if (HYD_IsActiveRbfPidSegment(fb) &&
                !HYD_ApplyActiveRbfDebugGain(fb, HYD_PARAM_PRESSURE_KP, value)) {
                return false;
            }
            fb->_params.pressureKp = value;
            break;
        case HYD_PARAM_PRESSURE_KP_HIGH:               fb->_params.pressureKpHigh = value; break;
        case HYD_PARAM_PRESSURE_GAIN_BAND:             fb->_params.pressureGainBand = value; break;
        case HYD_PARAM_PRESSURE_KI:
            if (HYD_IsActiveRbfPidSegment(fb) &&
                !HYD_ApplyActiveRbfDebugGain(fb, HYD_PARAM_PRESSURE_KI, value)) {
                return false;
            }
            fb->_params.pressureKi = value;
            break;
        case HYD_PARAM_PRESSURE_KD:
            if (HYD_IsActiveRbfPidSegment(fb) &&
                !HYD_ApplyActiveRbfDebugGain(fb, HYD_PARAM_PRESSURE_KD, value)) {
                return false;
            }
            fb->_params.pressureKd = value;
            break;
        case HYD_PARAM_PRESSURE_INTEGRAL_LIMIT:        fb->_params.pressureIntegralLimit = value; break;
        case HYD_PARAM_PRESSURE_DEADBAND:              fb->_params.pressureDeadband = value; break;
        case HYD_PARAM_PRESSURE_FILTER_ALPHA:          fb->_params.pressureFilterAlpha = value; break;
        case HYD_PARAM_PRESSURE_DERIVATIVE_FILTER_ALPHA: fb->_params.pressureDerivativeFilterAlpha = value; break;
        case HYD_PARAM_VELOCITY_KP:                    fb->_params.velocityKp = value; break;
        case HYD_PARAM_VELOCITY_DEADBAND:              fb->_params.velocityDeadband = value; break;
        case HYD_PARAM_VELOCITY_CORRECTION_LIMIT:      fb->_params.velocityCorrectionLimit = value; break;
        case HYD_PARAM_FLOW_TO_PUMP_SPEED_GAIN:
        case HYD_PARAM_PUMP_SPEED_LIMIT:
        case HYD_PARAM_PUMP_DISPLACEMENT:
        case HYD_PARAM_PUMP_VOLUMETRIC_EFF:
        case HYD_PARAM_PUMP_MAX_SPEED:
            return HYD_WritePumpCalibration(fb, (HYD_ParameterNumber)paramNumber, value);
        case HYD_PARAM_PRESSURE_CONTROLLER_TYPE:
            if (!HYD_IsValidPressureControllerParameter(value)) return false;
            fb->_params.pressureControllerType = value;
            break;
        case HYD_PARAM_DEFAULT_TARGET_FLOW:            fb->_params.defaultTargetFlow = value; break;
        case HYD_PARAM_CYLINDER_AREA_EXTEND:           fb->cylinderConfig.areaExtendMm2 = value; break;
        case HYD_PARAM_CYLINDER_AREA_RETRACT:          fb->cylinderConfig.areaRetractMm2 = value; break;
        case HYD_PARAM_CYLINDER_STROKE:                fb->cylinderConfig.strokeMm = value; break;
        case HYD_PARAM_KSYS_BAR_PER_RPM:
            if (!isfinite(value) || value < 0.0) return false;
            fb->_params.ksysBarPerRpm = value;
            break;
        case HYD_PARAM_HYDRAULIC_RESPONSE_DELAY:
            if (!isfinite(value) || value < 0.0 ||
                value > HYD_MAX_HYDRAULIC_RESPONSE_DELAY_MS) return false;
            fb->_params.responseDelayMs = value;
            break;
        case HYD_PARAM_ZERO_END_SETTLE_VELOCITY:
            if (!isfinite(value) || value < 0.0) return false;
            fb->_params.zeroEndSettleVelocity = value;
            break;
        case HYD_PARAM_KQ_BAR_PER_S_RPM:
            if (!isfinite(value) || value < 0.0) return false;
            fb->_params.kqBarPerSecRpm = value;
            break;
        case HYD_PARAM_PRESSURE_BRAKE_TIME:
            if (!isfinite(value) || value < 0.0 ||
                value > HYD_MAX_PRESSURE_BRAKE_TIME_MS) return false;
            fb->_params.pressureBrakeTimeMs = value;
            break;
        case HYD_PARAM_PUMP_RIPPLE_ORDER:
            if (!isfinite(value) || value < 0.0 ||
                value > (HYD_REAL)HYD_MAX_PUMP_RIPPLE_ORDER ||
                (HYD_REAL)(int)value != value) return false;
            fb->_params.pumpRippleOrder = value;
            break;
        case HYD_PARAM_PRESSURE_LIMIT_KP:
            if (!isfinite(value) || value < 0.0f) return false;
            fb->_params.pressureLimitKp = value;
            break;
        case HYD_PARAM_PRESSURE_LIMIT_KI:
            if (!isfinite(value) || value < 0.0f) return false;
            fb->_params.pressureLimitKi = value;
            break;
        case HYD_PARAM_PRESSURE_RELIEF_SPEED:
            if (!isfinite(value) || value < 0.0f) return false;
            fb->_params.pressureReliefSpeedRpm = value;
            break;
        case HYD_PARAM_PRESSURE_NOTCH_HZ:
            if (!isfinite(value) ||
                (value != 0.0f &&
                 (value < HYD_PRESSURE_NOTCH_MIN_HZ || value > HYD_PRESSURE_NOTCH_MAX_HZ))) {
                return false;
            }
            fb->_params.pressureNotchHz = value;
            break;
        case HYD_PARAM_PRESSURE_PUSH_MIN_BAR:
            if (!isfinite(value) || value < 0.0f) return false;
            fb->_params.pressurePushMinBar = value;
            break;
        case HYD_PARAM_PRESSURE_MOTION_MIN_VEL:
            if (!isfinite(value) || value < 0.0f) return false;
            fb->_params.pressureMotionMinVel = value;
            break;
        case HYD_PARAM_PRESSURE_LIMIT_BRAKE_BAR:
            if (!isfinite(value) || value < 0.0f) return false;
            fb->_params.pressureLimitBrakeBar = value;
            break;
        case HYD_PARAM_PRESSURE_LIMIT_KQ:
            if (!isfinite(value) || value < 0.0f) return false;
            fb->_params.pressureLimitKq = value;
            break;
        case HYD_PARAM_PRESSURE_FLOW_RISE_TIME:
            if (!HYD_CanWriteIdleCalibration(fb) || !isfinite(value) ||
                value < 0.0f || value > HYD_MAX_PRESSURE_FLOW_RISE_TIME_MS) return false;
            fb->_params.pressureFlowRiseTimeMs = value;
            break;
        case HYD_PARAM_STOP_REFERENCE_VELOCITY:
            if (!HYD_CanWriteIdleCalibration(fb) || !isfinite(value) || value < 0.0f) return false;
            fb->_params.stopReferenceVelocity = value;
            break;
        default: return false;
    }
    return true;
}

static HYD_BOOL HYD_IsActiveRbfPidSegment(const HYD_MotionControlFB* fb)
{
    HYD_PressureControllerType controller;

    if (fb == NULL || !fb->_activeSegmentValid ||
        fb->_activeSegment.mode != HYD_MODE_PRESSURE_CLOSED_LOOP) {
        return false;
    }

    controller = fb->_activeSegment.pressureController;
    return controller == HYD_PRESSURE_CONTROLLER_RBF_PID ||
           controller == HYD_PRESSURE_CONTROLLER_RBF_PI;
}

static void HYD_SetRbfDebugGainOnSegment(HYD_MotionSegment* segment,
                                         HYD_ParameterNumber parameter,
                                         HYD_REAL value,
                                         HYD_REAL minValue,
                                         HYD_REAL maxValue)
{
    if (segment == NULL) return;

    switch (parameter) {
        case HYD_PARAM_PRESSURE_KP:
            segment->pressureKp = value;
            segment->pressureRbfConfig.minKp = minValue;
            segment->pressureRbfConfig.maxKp = maxValue;
            break;
        case HYD_PARAM_PRESSURE_KI:
            segment->pressureKi = value;
            segment->pressureRbfConfig.minKi = minValue;
            segment->pressureRbfConfig.maxKi = maxValue;
            break;
        case HYD_PARAM_PRESSURE_KD:
            segment->pressureKd = value;
            segment->pressureRbfConfig.minKd = minValue;
            segment->pressureRbfConfig.maxKd = maxValue;
            break;
        default:
            break;
    }
}

static HYD_BOOL HYD_ApplyActiveRbfDebugGain(HYD_MotionControlFB* fb,
                                            HYD_ParameterNumber parameter,
                                            HYD_REAL value)
{
    const HYD_REAL gainWindowRatio = (HYD_REAL)HYD_RBF_DEBUG_GAIN_WINDOW_RATIO;
    HYD_REAL minValue;
    HYD_REAL maxValue;
    float runtimeValue;
    float runtimeMinValue;
    float runtimeMaxValue;
    float minKp;
    float maxKp;
    float minKi;
    float maxKi;
    float minKd;
    float maxKd;

    if (fb == NULL || !HYD_IsActiveRbfPidSegment(fb) ||
        !isfinite(value) || value <= 0.0) {
        return false;
    }

    /* Keep the adaptive window proportional to the requested gain. */
    minValue = value * ((HYD_REAL)1.0 - gainWindowRatio);
    maxValue = value * ((HYD_REAL)1.0 + gainWindowRatio);
    runtimeValue = (float)value;
    runtimeMinValue = (float)minValue;
    runtimeMaxValue = (float)maxValue;
    if (!isfinite(minValue) || !isfinite(maxValue) ||
        !isfinite(runtimeValue) || !isfinite(runtimeMinValue) ||
        !isfinite(runtimeMaxValue) || runtimeValue <= 0.0f ||
        runtimeMinValue <= 0.0f || runtimeMaxValue <= 0.0f) {
        return false;
    }

    HYD_SetRbfDebugGainOnSegment(&fb->_activeSegment, parameter,
                                 value, minValue, maxValue);
    if (fb->_activeSegmentSource == HYD_SEGMENT_SOURCE_DIRECT &&
        fb->DIRECT_SEGMENT_VALID) {
        HYD_SetRbfDebugGainOnSegment(&fb->DIRECT_SEGMENT, parameter,
                                     value, minValue, maxValue);
    } else if (fb->_activeSegmentSource == HYD_SEGMENT_SOURCE_RECIPE &&
               fb->STATE.currentSegmentIndex < fb->RECIPE_SIZE) {
        HYD_SetRbfDebugGainOnSegment(
            &fb->RECIPE[fb->STATE.currentSegmentIndex], parameter,
            value, minValue, maxValue);
    }

    /* Keep the PLC override authoritative when later config application
     * resolves an empty segment window back to the library defaults. */
    switch (parameter) {
        case HYD_PARAM_PRESSURE_KP:
            fb->_pressureController.rbfDebugGainOverrideMask |=
                HYD_RBF_GAIN_OVERRIDE_KP;
            fb->_activeSegment.pressureKp = value;
            break;
        case HYD_PARAM_PRESSURE_KI:
            fb->_pressureController.rbfDebugGainOverrideMask |=
                HYD_RBF_GAIN_OVERRIDE_KI;
            fb->_activeSegment.pressureKi = value;
            break;
        case HYD_PARAM_PRESSURE_KD:
            fb->_pressureController.rbfDebugGainOverrideMask |=
                HYD_RBF_GAIN_OVERRIDE_KD;
            fb->_activeSegment.pressureKd = value;
            break;
        default:
            return false;
    }

    if (fb->_pressureController.rbfInitialized) {
        minKp = fb->_pressureController.rbfPid.min_KP;
        maxKp = fb->_pressureController.rbfPid.max_KP;
        minKi = fb->_pressureController.rbfPid.min_KI;
        maxKi = fb->_pressureController.rbfPid.max_KI;
        minKd = fb->_pressureController.rbfPid.min_KD;
        maxKd = fb->_pressureController.rbfPid.max_KD;

        switch (parameter) {
            case HYD_PARAM_PRESSURE_KP:
                minKp = runtimeMinValue;
                maxKp = runtimeMaxValue;
                break;
            case HYD_PARAM_PRESSURE_KI:
                minKi = runtimeMinValue;
                maxKi = runtimeMaxValue;
                break;
            case HYD_PARAM_PRESSURE_KD:
                minKd = runtimeMinValue;
                maxKd = runtimeMaxValue;
                break;
            default:
                return false;
        }

        RBF_PID_SetParamLimits(
            &fb->_pressureController.rbfPid,
            minKp, maxKp, minKi, maxKi, minKd, maxKd);

        /* Treat SetParameter as a commissioning override for the current
         * adaptive gain: the requested value is the window center and must
         * become the live gain immediately, rather than only changing limits. */
        switch (parameter) {
            case HYD_PARAM_PRESSURE_KP:
                fb->_pressureController.rbfPid.KP = runtimeValue;
                break;
            case HYD_PARAM_PRESSURE_KI:
                fb->_pressureController.rbfPid.KI = runtimeValue;
                break;
            case HYD_PARAM_PRESSURE_KD:
                fb->_pressureController.rbfPid.KD = runtimeValue;
                fb->_pressureController.rbfPid.pid_mode_kd = runtimeValue;
                break;
            default:
                return false;
        }
    } else {
        /* Keep the requested value visible until the first controller
         * initialization applies the active segment's debug window. */
        switch (parameter) {
            case HYD_PARAM_PRESSURE_KP:
                fb->_pressureController.rbfPid.KP = runtimeValue;
                break;
            case HYD_PARAM_PRESSURE_KI:
                fb->_pressureController.rbfPid.KI = runtimeValue;
                break;
            case HYD_PARAM_PRESSURE_KD:
                fb->_pressureController.rbfPid.KD = runtimeValue;
                fb->_pressureController.rbfPid.pid_mode_kd = runtimeValue;
                break;
            default:
                return false;
        }
    }

    return true;
}

static HYD_BOOL HYD_IsValidPressureControllerParameter(HYD_REAL value)
{
    int strategy;

    if (!isfinite(value) ||
        value < (HYD_REAL)HYD_PRESSURE_CONTROLLER_NONE ||
        value > (HYD_REAL)HYD_PRESSURE_CONTROLLER_RBF_PI) {
        return false;
    }
    strategy = (int)value;
    if ((HYD_REAL)strategy != value) return false;

    switch ((HYD_PressureControllerType)strategy) {
        case HYD_PRESSURE_CONTROLLER_NONE:
        case HYD_PRESSURE_CONTROLLER_P:
        case HYD_PRESSURE_CONTROLLER_PI:
        case HYD_PRESSURE_CONTROLLER_PID:
        case HYD_PRESSURE_CONTROLLER_RBF_PID:
        case HYD_PRESSURE_CONTROLLER_RBF_PI:
            return true;
        default:
            return false;
    }
}

HYD_DirectCommandKind HYD_MotionControlFB_GetDirectOwnerKind(const HYD_MotionControlFB* fb) {
    return (fb != NULL) ? fb->_directOwnerKind : HYD_DIRECT_CMD_NONE;
}

HYD_DirectSessionState HYD_MotionControlFB_GetDirectSessionState(const HYD_MotionControlFB* fb) {
    return (fb != NULL) ? fb->_directSessionState : HYD_DIRECT_SESSION_IDLE;
}

uint32_t HYD_MotionControlFB_GetDirectCommandId(const HYD_MotionControlFB* fb) {
    if (fb == NULL || fb->_directOwnerKind == HYD_DIRECT_CMD_NONE ||
        fb->_directOwnerTicket == 0U || fb->_directOwnerTicket != (uint16_t)fb->_executionId ||
        fb->STATE.faultActive) {
        return 0U;
    }
    switch (fb->FB_STATE) {
        case HYD_FB_STATE_STARTING:
        case HYD_FB_STATE_RUNNING:
        case HYD_FB_STATE_HOLD:
        case HYD_FB_STATE_SEGMENT_COMPLETE:
        case HYD_FB_STATE_DONE:
            return fb->_executionId;
        default:
            return 0U;
    }
}

uint16_t HYD_MotionControlFB_GetDirectOwnerTicket(const HYD_MotionControlFB* fb) {
    return (fb != NULL) ? fb->_directOwnerTicket : 0U;
}

HYD_BOOL HYD_MotionControlFB_WasDirectTicketPreempted(const HYD_MotionControlFB* fb,
                                                      uint16_t ticket,
                                                      HYD_DirectCommandKind kind) {
    HYD_UINT8 i;

    if (fb == NULL || ticket == 0U || kind == HYD_DIRECT_CMD_NONE) {
        return false;
    }

    for (i = 0U; i < fb->_directPreemptedCount; i++) {
        if (fb->_directPreemptedTickets[i].ticket == ticket &&
            fb->_directPreemptedTickets[i].kind == kind) {
            return true;
        }
    }

    return false;
}

HYD_BOOL HYD_MotionControlFB_WasDirectTicketCompleted(const HYD_MotionControlFB* fb,
                                                      uint16_t ticket,
                                                      HYD_DirectCommandKind kind) {
    return fb != NULL && ticket != 0U && !fb->_directCompletedTicket.consumed &&
           (uint16_t)fb->_directCompletedTicket.ticket == ticket &&
           fb->_directCompletedTicket.kind == kind;
}

HYD_BOOL HYD_MotionControlFB_ConsumeDirectTicketCompleted(HYD_MotionControlFB* fb,
                                                          uint16_t ticket,
                                                          HYD_DirectCommandKind kind) {
    if (!HYD_MotionControlFB_WasDirectTicketCompleted(fb, ticket, kind)) {
        return false;
    }

    /* Legacy WORD callers (V1 _EXEC_ID, uint16_t) consume once so a second V1
     * FB instance polling the same completed receipt gets COMMANDABORTED rather
     * than a spurious Done signal. The full 32-bit ticket is kept so the V2
     * owner (which matches by COMMANDID, not _EXEC_ID) can still read its own
     * result after a V1 caller has consumed.
     *
     * 16-bit wrap-around note: after 65535 AdvanceExecutionId calls the low
     * 16 bits of _executionId repeat a previous value. In practice the V1
     * _EXEC_ID is zeroed when BUSY clears (Done or COMMANDABORTED), so a live
     * V1 FB cannot hold a stale non-zero _EXEC_ID across 65535 direct commands.
     * This is documented here rather than guarded in code (YAGNI). */
    fb->_directCompletedTicket.consumed = true;
    return true;
}

HYD_BOOL HYD_MotionControlFB_ApplyLiveUpdate(HYD_MotionControlFB* fb,
                                             const HYD_LiveUpdateRequest* request) {
    HYD_MotionSegment updated;
    HYD_DiagnosticCode code = HYD_DIAG_CODE_NONE;
    HYD_BOOL isSegmentActive;
    HYD_BOOL isSegmentCompleted;
    HYD_BOOL sameOwner;

    if (fb == NULL || request == NULL || request->flags == 0U) {
        return false;
    }

    sameOwner = (fb->_directOwnerKind == request->ownerKind &&
                 fb->_directOwnerTicket == request->ownerTicket);

    isSegmentActive = fb->_activeSegmentValid &&
                      fb->STATE.active &&
                      fb->_activeSegmentSource == HYD_SEGMENT_SOURCE_DIRECT &&
                      sameOwner;

    isSegmentCompleted = fb->STATE.finished &&
                         !fb->_activeSegmentValid &&
                         fb->DIRECT_SEGMENT_VALID &&
                         sameOwner;

    /* --- Case 1: Segment is currently running, apply update in-place --- */
    if (isSegmentActive) {
        HYD_BOOL directionChanged = false;
        HYD_MotionDirection previousDirection;
        HYD_MotionDirection updatedDirection;

        previousDirection = HYD_ResolveVelocityGainDirection(fb, &fb->_activeSegment);

        updated = fb->DIRECT_SEGMENT;

        if (!HYD_ApplyLiveUpdateOverrides(request, &updated)) {
            return false;
        }

        updatedDirection = HYD_ResolveVelocityGainDirection(fb, &updated);
        directionChanged = updatedDirection != previousDirection;

        /* Position-direction consistency check.
         * POSITIVE requires target >= current; NEGATIVE requires target <= current.
         * Check whenever target position or direction changes while direction is
         * forced — a fixed direction combined with an incompatible target is
         * always an error, regardless of whether the direction value itself
         * changed.  This mirrors the execRising-path check in
         * __mcl_cmd_MoveAbsolute. */
        if (updated.mode == HYD_MODE_POSITION) {
            HYD_BOOL needsConsistencyCheck = directionChanged ||
                ((request->flags & HYD_LIVE_UPDATE_TARGET_POSITION) != 0U);
            if (needsConsistencyCheck &&
                (updated.direction == HYD_DIRECTION_POSITIVE ||
                 updated.direction == HYD_DIRECTION_NEGATIVE)) {
                HYD_REAL posTolerance = HYD_Segment_GetPositionTolerance(&updated);
                HYD_BOOL conflict = false;
                if (updated.direction == HYD_DIRECTION_POSITIVE) {
                    conflict = (updated.targetPosition < fb->AXIS_REF.position - posTolerance);
                } else {
                    conflict = (updated.targetPosition > fb->AXIS_REF.position + posTolerance);
                }
                if (conflict) {
                    HYD_StateReporter_ReportDiagnostic(fb,
                        HYD_DIAG_CODE_PUMP_DIRECTION_CONFLICT,
                        HYD_DIAG_SEVERITY_WARNING,
                        fb->AXIS_REF.timestamp,
                        &updated,
                        &fb->STATE.references);
                    fb->ERROR_ID = HYD_DIAG_CODE_PUMP_DIRECTION_CONFLICT;
                    return false;
                }
            }
        }

        if (!HYD_RecipeValidator_ValidateSegment(&updated,
                                                 fb->STATE.currentSegmentIndex,
                                                 &code,
                                                 &fb->cylinderConfig)) {
            HYD_StateReporter_ReportDiagnostic(fb,
                                               code,
                                               HYD_DIAG_SEVERITY_WARNING,
                                               fb->AXIS_REF.timestamp,
                                               &fb->_activeSegment,
                                               &fb->STATE.references);
            return false;
        }

        fb->DIRECT_SEGMENT = updated;
        fb->_activeSegment = updated;
        HYD_ApplyVelocityToFlowGainResolution(fb, &fb->_activeSegment);

        /* Effective direction change: recalculate area-derived gain and
         * restart the planner baseline from the new physical direction. */
        if (directionChanged) {
            if (fb->_activeSegment.mode != HYD_MODE_PRESSURE_CLOSED_LOOP) {
                HYD_RecalculateVelocityFlowLimit(&fb->_activeSegment);
            }
            /* Re-prime WITHOUT flow carryover — direction flip is a fresh start */
            if (!HYD_PrimeSegmentControllers(
                    fb, &fb->_activeSegment, fb->AXIS_REF.timestamp, false)) {
                return false;
            }
        }

        HYD_StateReporter_SetPlannedDirection(fb, fb->_activeSegment.direction);
        HYD_StateReporter_SetSegmentTag(fb, fb->_activeSegment.segmentTag);
        HYD_StateReporter_SetSegmentSource(fb, fb->_activeSegmentSource);
        HYD_StateReporter_ClearCurrentDiagnostic(fb);

        if (fb->_directPendingValid && fb->_directBlendContext.active) {
            (void)HYD_TryCreateDirectBlendContext(fb,
                                                  fb->_directPendingBufferMode,
                                                  &fb->_directPendingSegment);
        }

        return true;
    }

    /* --- Case 2: Segment completed, same owner, CONTINUOUSUPDATE.
     *             Re-build from DIRECT_SEGMENT and re-start execution. --- */
    if (isSegmentCompleted) {
        HYD_TIME timestamp = fb->AXIS_REF.timestamp;
        HYD_BOOL directionChanged = false;
        HYD_MotionDirection previousDirection;
        HYD_MotionDirection updatedDirection;

        updated = fb->DIRECT_SEGMENT;
        previousDirection = HYD_ResolveVelocityGainDirection(fb, &fb->DIRECT_SEGMENT);

        if (!HYD_ApplyLiveUpdateOverrides(request, &updated)) {
            return false;
        }

        updatedDirection = HYD_ResolveVelocityGainDirection(fb, &updated);
        directionChanged = updatedDirection != previousDirection;

        /* PLCopen CONTINUOUSUPDATE guard: restart only when the Position
         * INPUT has actually changed, not when position feedback drifts.
         *
         * Without this guard, post-completion axis drift (inertia, valve
         * dynamics, feedback noise) that moves AXIS_REF.position outside
         * the position tolerance triggers a restart on every scan, causing
         * DONE↔BUSY oscillation.  This is especially severe on reverse-
         * direction moves where hydraulic forces resist braking.
         *
         * Compare the requested target with DIRECT_SEGMENT's current target.
         * If they match within position tolerance, the user has not moved
         * the Position input — the segment should stay DONE.
         */
        if ((request->flags & HYD_LIVE_UPDATE_TARGET_POSITION) != 0U) {
            HYD_REAL posTolerance = HYD_Segment_GetPositionTolerance(&updated);
            HYD_REAL targetDelta = fabs(updated.targetPosition - fb->DIRECT_SEGMENT.targetPosition);
            if (targetDelta <= posTolerance) {
                /* Target position input hasn't changed — update
                 * DIRECT_SEGMENT for reference but do NOT re-start. */
                fb->DIRECT_SEGMENT = updated;
                return true;
            }
        }

        /* Secondary guard: even if the target changed, if the axis is
         * already at the new target position, don't restart (would cause
         * immediate re-completion and DONE oscillation). */
        if ((request->flags & HYD_LIVE_UPDATE_TARGET_POSITION) != 0U) {
            HYD_REAL posTolerance = HYD_Segment_GetPositionTolerance(&updated);
            if (fabs(fb->AXIS_REF.position - updated.targetPosition) <= posTolerance) {
                fb->DIRECT_SEGMENT = updated;
                return true;
            }
        }

        /* Position-direction consistency check.
         * POSITIVE requires target >= current; NEGATIVE requires target <= current.
         * When direction is forced, a target that requires moving in the opposite
         * direction is always an error.  This mirrors the same check in the
         * isSegmentActive path and the execRising-path check in
         * __mcl_cmd_MoveAbsolute. */
        if (updated.mode == HYD_MODE_POSITION) {
            if (updated.direction == HYD_DIRECTION_POSITIVE ||
                updated.direction == HYD_DIRECTION_NEGATIVE) {
                HYD_REAL posTolerance = HYD_Segment_GetPositionTolerance(&updated);
                HYD_BOOL conflict = false;
                if (updated.direction == HYD_DIRECTION_POSITIVE) {
                    conflict = (updated.targetPosition < fb->AXIS_REF.position - posTolerance);
                } else {
                    conflict = (updated.targetPosition > fb->AXIS_REF.position + posTolerance);
                }
                if (conflict) {
                    HYD_StateReporter_ReportDiagnostic(fb,
                        HYD_DIAG_CODE_PUMP_DIRECTION_CONFLICT,
                        HYD_DIAG_SEVERITY_WARNING,
                        timestamp,
                        &updated,
                        &fb->STATE.references);
                    fb->ERROR_ID = HYD_DIAG_CODE_PUMP_DIRECTION_CONFLICT;
                    return false;
                }
            }
        }

        if (!HYD_RecipeValidator_ValidateSegment(&updated,
                                                 fb->STATE.currentSegmentIndex,
                                                 &code,
                                                 &fb->cylinderConfig)) {
            HYD_StateReporter_ReportDiagnostic(fb,
                                               code,
                                               HYD_DIAG_SEVERITY_WARNING,
                                               timestamp,
                                               &fb->DIRECT_SEGMENT,
                                               &fb->STATE.references);
            return false;
        }

        /* Update DIRECT_SEGMENT so subsequent reactivations use new params */
        fb->DIRECT_SEGMENT = updated;

        /* Capture previous segment mode for bumpless carry-over BEFORE
         * ResetRuntimeActuation clears _activeSegmentValid. */
        fb->_previousSegmentMode = fb->_activeSegment.mode;

        HYD_SafetyStateManager_ResetRuntimeActuation(fb);
        HYD_StateReporter_ApplySafeOutputs(fb);
        HYD_StateReporter_ResetTransitionFlags(fb);

        fb->_activeSegment = updated;
        fb->_activeSegmentValid = true;
        fb->_activeSegmentSource = HYD_SEGMENT_SOURCE_DIRECT;

        HYD_ApplyVelocityToFlowGainResolution(fb, &fb->_activeSegment);
        if (directionChanged &&
            fb->_activeSegment.mode != HYD_MODE_PRESSURE_CLOSED_LOOP) {
            HYD_RecalculateVelocityFlowLimit(&fb->_activeSegment);
        }

        fb->_segmentStartTime = timestamp;
        fb->_simSegmentStartTick = fb->_simTick;
        fb->_holdStateTime = 0.0;
        fb->_simHoldStartTick = 0U;
        fb->_segmentChangedFlag = true;
        fb->SEGMENT_COMPLETED = false;

        HYD_ResetCriteriaForSegment(fb, &updated);

        /* Prime controllers with no flow carryover (fresh start) */
        if (!HYD_PrimeSegmentControllers(
                fb, &fb->_activeSegment, timestamp, false)) {
            return false;
        }

        HYD_StateReporter_SetSegmentTag(fb, fb->_activeSegment.segmentTag);
        HYD_StateReporter_SetSegmentSource(fb, HYD_SEGMENT_SOURCE_DIRECT);
        HYD_StateReporter_ClearCurrentDiagnostic(fb);
        HYD_StateReporter_SetActive(fb, true);
        HYD_StateReporter_SetFinished(fb, false);
        HYD_StateReporter_SetFault(fb, false);
        HYD_StateReporter_SetStatus(fb, HYD_STATUS_RUNNING);
        HYD_StateReporter_SetPlannedDirection(fb, fb->_activeSegment.direction);
        HYD_StateReporter_SetFbState(fb, HYD_FB_STATE_STARTING);

        /* NOTE: _executionId is NOT incremented — keep same ownership epoch
         * so the IEC MoveAbsolute FB does not lose its _EXEC_ID match. */
        if (request->ownerKind == HYD_DIRECT_CMD_MOVE_CONTINUOUS_ABSOLUTE) {
            fb->_directOwnerKind = HYD_DIRECT_CMD_MOVE_CONTINUOUS_ABSOLUTE;
            fb->_directContinuousAbsolute.ownerTicket = fb->_directOwnerTicket;
        } else {
            fb->_directOwnerKind = HYD_InferDirectCommandKindFromSegment(&updated);
            HYD_ClearContinuousAbsoluteContext(&fb->_directContinuousAbsolute);
        }
        fb->_directSessionState = HYD_DIRECT_SESSION_RUNNING;

        /* Clear stale completion record so a future completion is detected
         * as a fresh event, not mistaken for the old one. */
        fb->_directCompletedTicket.ticket = 0U;
        fb->_directCompletedTicket.kind = HYD_DIRECT_CMD_NONE;

        return true;
    }

    /* --- Case 3: Not authorized --- */
    if ((request->flags & HYD_LIVE_UPDATE_CONTINUOUS_UPDATE) != 0U) {
        /* Continuous update stream — suppress diagnostic to avoid
         * per-cycle alarm flood. The PLC process layer handles the
         * FB-level ERROR output. */
        return false;
    }



    HYD_StateReporter_ReportDiagnostic(fb,
                                       HYD_DIAG_CODE_COMMAND_NOT_ALLOWED,
                                       HYD_DIAG_SEVERITY_WARNING,
                                       fb->AXIS_REF.timestamp,
                                       fb->_activeSegmentValid ? &fb->_activeSegment : NULL,
                                       &fb->STATE.references);
    return false;
}

HYD_BOOL HYD_MotionControlFB_ReadBoolParameter(const HYD_MotionControlFB* fb, int paramNumber, HYD_BOOL* value)
{
    if (fb == NULL || value == NULL) return false;
    if (paramNumber != HYD_PARAM_USE_SIMULATION) return false;

    *value = fb->_params.useSimulation;
    return true;
}

HYD_BOOL HYD_MotionControlFB_WriteBoolParameter(HYD_MotionControlFB* fb, int paramNumber, HYD_BOOL value)
{
    if (fb == NULL) return false;
    if (paramNumber != HYD_PARAM_USE_SIMULATION) return false;

    fb->_params.useSimulation = value;
    fb->_useSimulation = value;
    return true;
}
