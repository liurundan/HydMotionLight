#ifndef HYD_PRESSURE_CONTROLLER_H
#define HYD_PRESSURE_CONTROLLER_H

#include "common_types.h"
#include "rbf_pid.h"
#include "pressure_ripple_comp.h"
#include "notch_filter.h"

#define HYD_RBF_GAIN_OVERRIDE_KP 0x01u
#define HYD_RBF_GAIN_OVERRIDE_KI 0x02u
#define HYD_RBF_GAIN_OVERRIDE_KD 0x04u
#define HYD_RBF_DEBUG_GAIN_WINDOW_RATIO 0.20f

/* Zero-target release phases (HYD_PressureControllerState.zeroDumpPhase). */
#define HYD_PRESSURE_DUMP_IDLE    0u  /* segment target above zero */
#define HYD_PRESSURE_DUMP_RUNNING 1u  /* full relief flow */
#define HYD_PRESSURE_DUMP_FADING  2u  /* relief flow fading out */
#define HYD_PRESSURE_DUMP_DONE    3u  /* released, output 0 until re-armed */

typedef struct {
    HYD_REAL targetPressure;
    HYD_REAL measuredPressure;
    HYD_REAL feedforwardFlow;
    HYD_REAL outputMin;
    HYD_REAL outputMax;
    HYD_REAL flowToPumpSpeedGain;  /* rpm per L/min, > 0 — used by RBF PID for fMaxFlow derivation */
    HYD_REAL pumpSpeedLimit;       /* rpm, >= 0 — pump speed upper bound */
    HYD_TIME timestamp;
    HYD_REAL systemGainBarPerRpm;  /* offline calibrated Ksys [bar/rpm], 0 disables */
    HYD_PumpFeedback pumpFeedback;  /* shared system-level pump feedback snapshot */
    HYD_REAL targetPressureRate;    /* bar/s, profiled reference slope; 0 with the legacy ramp */
    HYD_REAL kqBarPerSecRpm;        /* bar/s per rpm; > 0 with a non-RBF strategy selects the model path */
    HYD_UINT8 pumpRippleOrder;      /* ripples per pump revolution; 0 disables ripple compensation */
    HYD_PressureRippleCompState* rippleComp; /* learned ripple, owned by the caller; NULL disables it */
    /* Motion flow feed (docs/data_deg/bug3/105_PI低压模保提速方案.md §3), model path only. */
    HYD_REAL motionFeedMaxTarget;   /* bar, parameter 44: segment targets below it may feed; 0 disables */
    HYD_REAL motionFeedMinVelocity; /* mm/s, parameter 45; 0 disables */
    HYD_REAL drivenVelocity;        /* mm/s, filtered position rate along the drive direction */
    HYD_REAL flowRisePerScan;      /* L/min per 1 ms, parameter 48, zero disables */
} HYD_PressureControllerInput;

/* One pressure target. preRequest is before protection. The last final
 * command is owned by the axis. Flags are internal, never serialized. */
typedef struct {
    HYD_REAL target, rawCap, hardCap, admitted, preRequest;
    HYD_REAL gap, peakPressure;
    HYD_UINT16 recoveryScans;
    HYD_UINT8 trackLeft, recoveries, stableScans, underScans;
    HYD_BOOL valid:1, sawPush:1, active:1, rising:1, recovering:1;
    HYD_BOOL recoveryPending:1, gentleRecovery:1, reached:1;
    HYD_BOOL settled:1, exhausted:1, capReduced:1, wasLimited:1;
    HYD_BOOL requestClipped:1, reconnect:1;
} HYD_PressureFlowStepState;

/* Both upstream and final limits use the same increment in L/min. */
static inline HYD_REAL HYD_PressureFlowStepDelta(const HYD_PressureFlowStepState* step,
                                                 HYD_REAL risePerScan) {
    if (step->capReduced) return 0.0f;
    return step->recovering && step->gentleRecovery
        ? risePerScan * HYD_PRESSURE_STEP_GENTLE_RATIO : risePerScan;
}

typedef struct {
    HYD_BOOL initialized;
    HYD_BOOL trackingRequested;
    HYD_BOOL rbfInitialized;
    HYD_UINT8 rbfDebugGainOverrideMask; /* Active segment PLC debug gains. */
    HYD_REAL integralOutput;
    HYD_REAL previousError;
    HYD_REAL previousFilteredPressure;
    HYD_REAL previousFilteredPressureRate;
    HYD_REAL previousOutput;
    HYD_TIME previousTimestamp;
    HYD_REAL previousTargetPressure;
    HYD_BOOL targetPressureInitialized;
    HYD_BOOL reliefActive;
    HYD_PressureControllerType activeStrategy;
    HYD_BOOL pushActive;       /* spec 2026-12-05 §4.1: flow cap, integral held (padding byte on short-enum targets) */
    RBF_PID_Handle rbfPid;
    HYD_REAL referenceDelay[HYD_PRESSURE_REF_DELAY_SAMPLES]; /* model path: reference history */
    HYD_UINT8 referenceDelayIndex;
    HYD_BOOL referenceDelayPrimed;
    HYD_UINT8 zeroDumpPhase;   /* HYD_PRESSURE_DUMP_*: target-0 maximum-rate release */
    HYD_UINT8 pushLagCount;    /* scans with reference − P above HYD_THRESH_PRESSURE_PUSH_LAG_BAR (padding byte) */
    HYD_REAL zeroDumpScale;    /* relief flow weight, 1 -> 0 while fading */
    HYD_REAL pushRate;         /* bar/s, push-only filtered dP/dt (HYD_THRESH_PRESSURE_PUSH_RATE_ALPHA) */
    HYD_REAL motionShare;      /* motion flow feed share s in [0, 1] (HYD_THRESH_PRESSURE_MOTION_*) */
    HYD_NotchFilter notch;     /* PI error feedback notch, parameter 43 (spec 2026-12-05 §4.2) */
    HYD_PressureFlowStepState flowStep;
} HYD_PressureControllerState;

typedef struct {
    HYD_PressureControllerType appliedStrategy;
    HYD_REAL targetPressure;
    HYD_REAL filteredPressure;
    HYD_REAL filteredPressureRate;
    HYD_REAL controlError;
    HYD_REAL proportionalTerm;
    HYD_REAL integralTerm;
    HYD_REAL derivativeTerm;
    HYD_REAL trackingTerm;
    HYD_REAL feedforwardFlow;
    HYD_REAL feedbackFlow;
    HYD_REAL unsaturatedOutputFlow;
    HYD_REAL outputFlow;
    HYD_REAL requestedOutputMin;
    HYD_REAL reliefPolicyMin;
    HYD_REAL pumpCapabilityMin;
    HYD_REAL effectiveOutputMin;
    HYD_REAL samplingPeriod;
    HYD_REAL adaptiveKp;
    HYD_REAL adaptiveKi;
    HYD_REAL adaptiveKd;
    HYD_REAL adaptiveJacobian;
    HYD_BOOL trackingApplied;
    HYD_BOOL saturated;
    HYD_BOOL adaptiveActive;
    HYD_BOOL reliefActive;
    HYD_REAL referencePressureRate; /* bar/s, model path only */
    HYD_REAL rippleCompFlow;        /* L/min, model path only */
    HYD_REAL previousIntegral;     /* before this scan, for downstream anti-windup */
} HYD_PressureControllerOutput;

typedef enum {
    HYD_PRESSURE_PUSH_NONE = 0,   /* normal 2-DOF control this scan */
    HYD_PRESSURE_PUSH_ACTIVE,     /* push: reference on P, output = flow cap */
    HYD_PRESSURE_PUSH_HANDOVER    /* seed the reference, then run normally */
} HYD_PressurePushAction;
typedef struct {
    HYD_REAL targetPressure;      /* segment target [bar] */
    HYD_REAL measuredPressure;    /* AXIS_REF.pressure, MA3 in the process layer [bar] */
    HYD_REAL referencePressure;   /* profiled reference before this scan's step [bar] */
    HYD_REAL minTargetPressure;   /* parameter 44 [bar]; 0 disables push */
    HYD_BOOL targetRaised;        /* new segment, or the target rose this scan */
    HYD_BOOL allowed;             /* profiled model path available this scan */
} HYD_PressurePushInput;
typedef struct {
    HYD_PressurePushAction action;
    HYD_REAL seedPressure;        /* ACTIVE: P; HANDOVER: min(P + v·Td, T) [bar] */
    HYD_REAL seedRate;            /* ACTIVE/HANDOVER: v = max(push-filtered dP/dt, 0) [bar/s]; ignore on NONE */
} HYD_PressurePushOutput;

void HYD_PressureController_ClearState(HYD_PressureControllerState* state);
void HYD_PressureController_InitState(HYD_PressureControllerState* state,
                                      HYD_REAL initialPressure,
                                      HYD_REAL initialOutputFlow,
                                      HYD_TIME timestamp);
void HYD_PressureController_RequestTracking(HYD_PressureControllerState* state,
                                           HYD_REAL trackedOutputFlow);
/* True while the controller handles a zero target (segment target below
 * HYD_THRESH_PRESSURE_ZERO_TARGET_BAR): the caller restarts the pressure
 * reference at the measured pressure when the target leaves zero. */
HYD_BOOL HYD_PressureController_IsZeroTargetActive(const HYD_PressureControllerState* state);
/* Leak (holding) flow at the given pressure, p/(ksys·gain) [L/min]; 0 when
 * ksys or gain is not a positive finite value. */
HYD_REAL HYD_PressureController_HoldFlow(HYD_REAL pressure,
                                         HYD_REAL ksysBarPerRpm,
                                         HYD_REAL flowToPumpSpeedGain);
/* Reference slope bounds for the profiled pressure ramp (spec 2026-11-23 §4.3):
 * rise = η·Kq_f·max(outputMax − P/R_f, r·outputMax),
 * fall = η·Kq_f·max(|reliefFlow| + P/R_f, r·outputMax),
 * Kq_f = kq·gain, R_f = ksys·gain (ksys = 0 drops the leak term).
 * Returns false (and zero bounds) when kq, gain or outputMax is not positive. */
HYD_BOOL HYD_PressureController_ResolveRateLimits(HYD_REAL kqBarPerSecRpm,
                                                  HYD_REAL ksysBarPerRpm,
                                                  HYD_REAL flowToPumpSpeedGain,
                                                  HYD_REAL targetPressure,
                                                  HYD_REAL outputMax,
                                                  HYD_REAL reliefFlow,
                                                  HYD_REAL* riseRate,
                                                  HYD_REAL* fallRate);
/* Once per pressure scan, before UpdatePush. Returns the admitted flow cap.
 * lastApplied is the previous final axis request. risePerScan is the same
 * L/min increment passed to Execute and the final output guard. */
HYD_REAL HYD_PressureController_PrepareFlowStep(
    HYD_PressureControllerState* state, HYD_REAL target, HYD_REAL rawCap,
    HYD_REAL hardCap, HYD_REAL lastApplied, HYD_REAL risePerScan, HYD_BOOL eligible);
/* Pressure push/handover decision (spec 2026-12-05 §4.1), called once per scan
 * before the reference step. Updates the push-only dP/dt from the last
 * scan's pressure. ACTIVE: put the reference on seedPressure with slope
 * seedRate; Execute then outputs the flow cap with the integral held.
 * HANDOVER: seed the reference at seedPressure (P led by the loop delay) and
 * step normally; the delay line is already filled along the measured slope. */
void HYD_PressureController_UpdatePush(HYD_PressureControllerState* state,
                                       const HYD_PressurePushInput* input,
                                       HYD_PressurePushOutput* output);
/* Parameter 43 (spec 2026-12-05 §4.2): call after InitState; 0 keeps the
 * pass-through. The notch starts in steady state at initialPressure. */
void HYD_PressureController_ConfigureNotch(HYD_PressureControllerState* state,
                                           HYD_REAL centerHz, HYD_REAL initialPressure);
void HYD_PressureController_Execute(const HYD_MotionSegment* segment,
                                    HYD_PressureControllerState* state,
                                    const HYD_PressureControllerInput* input,
                                    HYD_PressureControllerOutput* output);

#endif /* HYD_PRESSURE_CONTROLLER_H */
