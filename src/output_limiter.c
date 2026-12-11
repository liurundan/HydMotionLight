#include "output_limiter.h"
#include <math.h>
#include "hyd_config.h"

#define HYD_DEFAULT_DERATE_RATIO 0.5

static HYD_BOOL HYD_OutputLimiter_IsFinite(HYD_REAL value) {
    return isfinite(value) ? true : false;
}

/* Resolve one lower bound for both flow and speed.  The strategy bound is
 * authoritative when supplied; the pump reverse capability remains the hard
 * safety boundary.  The legacy flag is retained only for old callers that
 * leave minimumFlow at zero. */
static void HYD_OutputLimiter_GetLimits(
    const HYD_OutputLimiterInput* input,
    HYD_REAL* minFlow,
    HYD_REAL* minSpeed)
{
    HYD_REAL hardwareMinFlow = 0.0;
    HYD_REAL strategyMinFlow = input->minimumFlow;

    if (input->flowToPumpSpeedGain > 0.0 && input->pumpSpeedLimit > 0.0) {
        hardwareMinFlow = -input->pumpSpeedLimit *
                          HYD_PUMP_NEGATIVE_SPEED_RATIO /
                          input->flowToPumpSpeedGain;
    }

    if (!HYD_OutputLimiter_IsFinite(strategyMinFlow)) {
        strategyMinFlow = 0.0;
    } else if (strategyMinFlow == 0.0 && input->allowNegativeFlow) {
        /* Preserve the pre-minimumFlow ABI for existing callers. */
        strategyMinFlow = hardwareMinFlow;
    }

    *minFlow = (strategyMinFlow > hardwareMinFlow)
        ? strategyMinFlow : hardwareMinFlow;
    *minSpeed = *minFlow * input->flowToPumpSpeedGain;
}

static HYD_REAL HYD_OutputLimiter_ResolveDerateRatio(HYD_REAL configuredRatio) {
    if (HYD_OutputLimiter_IsFinite(configuredRatio) &&
        configuredRatio > 0.0 &&
        configuredRatio < 1.0) {
        return configuredRatio;
    }

    return HYD_DEFAULT_DERATE_RATIO;
}

void HYD_OutputLimiter_Execute(const HYD_OutputLimiterInput* input,
                               HYD_OutputLimiterOutput* output) {
    HYD_REAL commandFlow;
    HYD_REAL pumpSpeed;
    HYD_REAL ratio;

    if (output == NULL) {
        return;
    }

    output->commandFlow = 0.0;
    output->pumpSpeed = 0.0;
    output->derated = false;

    if (input == NULL) {
        return;
    }

    if (input->protectionAction == HYD_PROTECTION_ACTION_STOP) {
        return;
    }

    if (!HYD_OutputLimiter_IsFinite(input->requestedFlow) ||
        !HYD_OutputLimiter_IsFinite(input->requestedPumpSpeed) ||
        !HYD_OutputLimiter_IsFinite(input->flowToPumpSpeedGain) ||
        !HYD_OutputLimiter_IsFinite(input->pumpSpeedLimit) ||
        input->flowToPumpSpeedGain <= 0.0 ||
        input->pumpSpeedLimit < 0.0) {
        return;
    }

    HYD_REAL minFlow, minSpeed;
    HYD_OutputLimiter_GetLimits(input, &minFlow, &minSpeed);
    commandFlow = (input->requestedFlow > minFlow) ? input->requestedFlow : minFlow;
    pumpSpeed   = (input->requestedPumpSpeed > minSpeed) ? input->requestedPumpSpeed : minSpeed;

    if (input->protectionAction == HYD_PROTECTION_ACTION_DERATE) {
        ratio = HYD_OutputLimiter_ResolveDerateRatio(input->derateRatio);
        commandFlow *= ratio;
        pumpSpeed *= ratio;
        output->derated = true;
    }

    /* --- pumpSpeedLimit 硬裁剪（最终兜底） --- */
    {
        HYD_REAL lo = minSpeed;
        HYD_REAL hi = input->pumpSpeedLimit;
        if (pumpSpeed > hi) {
            pumpSpeed = hi;
            commandFlow = pumpSpeed / input->flowToPumpSpeedGain;
        } else if (pumpSpeed < lo) {
            pumpSpeed = lo;
            commandFlow = pumpSpeed / input->flowToPumpSpeedGain;
        }
    }

    output->commandFlow = commandFlow;
    output->pumpSpeed = pumpSpeed;
}

void HYD_OutputLimiter_ResetState(HYD_OutputLimiterState* state) {
    unsigned int index;

    if (state == NULL) return;
    state->pressureLimitActive = false;
    state->pressureLimitIntegral = 0.0f;
    state->softLimitBreachActive = false;
    state->softLimitBreachStartTime = 0.0;
    state->softLimitFaultEscalated = false;

    /* 限压制动：回到待命，测量滤波待预置（spec 2026-12-10 §4.3 段开始） */
    state->brakePrimed = false;
    state->brakeEngaged = false;
    state->brakeReachedLatch = false;
    state->brakeDelayIndex = 0U;
    state->brakePrevPressure = 0.0f;
    state->brakeRate = 0.0f;
    state->brakeVelocity = 0.0f;
    state->brakeReference = 0.0f;
    state->brakeReferenceRate = 0.0f;
    state->brakeLimit = 0.0f;
    for (index = 0U; index < (unsigned int)HYD_PRESSURE_REF_DELAY_SAMPLES; ++index) {
        state->brakeDelay[index] = 0.0f;
    }
}

static HYD_BOOL HYD_OutputLimiter_IsFinitePositive(HYD_REAL value) {
    return (value > 0.0f && HYD_OutputLimiter_IsFinite(value)) ? true : false;
}

HYD_BOOL HYD_OutputLimiter_IsBrakeEnabled(const HYD_OutputLimiterInput* input) {
    if (input == NULL) return false;
    return (HYD_OutputLimiter_IsFinitePositive(input->pressureLimitBrakeMarginBar) &&
            HYD_OutputLimiter_IsFinitePositive(input->effectiveMaxPressure) &&
            HYD_OutputLimiter_IsFinitePositive(input->pressureLimitKq) &&
            HYD_OutputLimiter_IsFinitePositive(input->ksysBarPerRpm) &&
            HYD_OutputLimiter_IsFinitePositive(input->flowToPumpSpeedGain) &&
            HYD_OutputLimiter_IsFinitePositive(input->velocityToFlowGain)) ? true : false;
}

/* ============================================================================
 * 速度段限压 PI（spec 2026-11-26 §4.1）
 * ----------------------------------------------------------------------------
 * 速度链路流量 Q_v 与限压 PI 输出 Q_p 取小：
 *   e   = Plim − P（P 不滤波）
 *   Q_p = Kp·e + I
 *   选中（Q_p < Q_v）：输出 Q_p，然后 I ← clamp(I + Ki·e·dt, 0, Qmax)
 *   未选中：输出 Q_v；下一拍 I 取上一拍实际执行流量（外部复位反馈）
 * 压力越接近 Plim，Q_p 比上一拍流量高出 Kp·e 越少，到 Plim 时接管；
 * 负载下降后 Q_p 连续升过 Q_v，自动回到速度控制。
 * actualPressure 与 effectiveMaxPressure 同为 bar。
 * 返回本拍流量上限；*selected 为 true 表示压力环被选中。
 * ============================================================================ */
static HYD_REAL HYD_OutputLimiter_ApplyPressureLimit(
    const HYD_OutputLimiterInput* input,
    HYD_OutputLimiterState* state,
    HYD_REAL velocityFlow,
    HYD_REAL maxFlow,
    HYD_BOOL* selected)
{
    HYD_REAL kp;
    HYD_REAL ki;
    HYD_REAL dt;
    HYD_REAL error;
    HYD_REAL integral;
    HYD_REAL pressureFlow;

    *selected = false;
    if (!(input->effectiveMaxPressure > 0.0f) ||
        !HYD_OutputLimiter_IsFinite(input->effectiveMaxPressure) ||
        !HYD_OutputLimiter_IsFinite(input->actualPressure)) {
        state->pressureLimitActive = false;
        return velocityFlow;
    }

    kp = (input->pressureLimitKp > 0.0f &&
          HYD_OutputLimiter_IsFinite(input->pressureLimitKp))
        ? input->pressureLimitKp : HYD_THRESH_PRESSURE_LIMIT_PI_KP;
    ki = (input->pressureLimitKi > 0.0f &&
          HYD_OutputLimiter_IsFinite(input->pressureLimitKi))
        ? input->pressureLimitKi : HYD_THRESH_PRESSURE_LIMIT_PI_KI;
    dt = input->deltaTime;
    if (!HYD_OutputLimiter_IsFinite(dt) || dt <= 0.0f) {
        dt = 0.001f;
    } else if (dt > 0.1f) {
        dt = 0.1f;
    }

    if (state->pressureLimitActive) {
        integral = state->pressureLimitIntegral;
    } else {
        integral = HYD_OutputLimiter_IsFinite(input->previousCommandFlow)
            ? input->previousCommandFlow : 0.0f;
        if (integral < 0.0f) {
            integral = 0.0f;
        } else if (integral > maxFlow) {
            integral = maxFlow;
        }
    }

    error = input->effectiveMaxPressure - input->actualPressure;
    pressureFlow = kp * error + integral;
    if (pressureFlow < velocityFlow) {
        *selected = true;
        integral += ki * error * dt;
        if (integral < 0.0f) {
            integral = 0.0f;
        } else if (integral > maxFlow) {
            integral = maxFlow;
        }
    }

    state->pressureLimitActive = *selected;
    state->pressureLimitIntegral = integral;
    return *selected ? pressureFlow : velocityFlow;
}

/* 制动模式的 kp/ki/dt：取法与 HYD_OutputLimiter_ApplyPressureLimit 相同（参数 40/41，0 用默认；
 * dt 非正或非有限按 1 ms，上限 0.1 s）。该函数为参数 46 = 0 逐拍一致保持原样，这里单列一份。 */
static void HYD_OutputLimiter_ResolveBrakeTuning(
    const HYD_OutputLimiterInput* input,
    HYD_REAL* kp,
    HYD_REAL* ki,
    HYD_REAL* dt)
{
    *kp = (input->pressureLimitKp > 0.0f &&
           HYD_OutputLimiter_IsFinite(input->pressureLimitKp))
        ? input->pressureLimitKp : HYD_THRESH_PRESSURE_LIMIT_PI_KP;
    *ki = (input->pressureLimitKi > 0.0f &&
           HYD_OutputLimiter_IsFinite(input->pressureLimitKi))
        ? input->pressureLimitKi : HYD_THRESH_PRESSURE_LIMIT_PI_KI;
    *dt = input->deltaTime;
    if (!HYD_OutputLimiter_IsFinite(*dt) || *dt <= 0.0f) {
        *dt = 0.001f;
    } else if (*dt > 0.1f) {
        *dt = 0.1f;
    }
}

/* ============================================================================
 * 速度段限压制动点交接（spec 2026-12-10 §4.3–§4.5，参数 46 > 0）
 * ----------------------------------------------------------------------------
 * 待命：输出 Q_v，只更新 Ṗ、vs 滤波；Plim − P ≤ D(v) = v·Td + v²/(2·DECEL) + M
 *       且未被段末判断（§4.5）推迟时交接。
 * 交接：参考 r 超前 Td 起步，延迟线沿实测斜率预置（最旧一格 min(P, Plim)），
 *       积分按上一拍实际执行流量无扰接续（仅交接拍无扰：预置积分大于 Qhold 时
 *       ——ACT_VELOCITY 未接或符号接反——下一拍被截到 Qhold，流量台阶降到
 *       保压流量附近，见 spec §4.7）。
 * 交接后（§4.4）：参考按 DECEL 制动到 Plim；
 *       Q = ṙ/(Kq·G) + r/(ksys·G) + Kv·vs + Kp·(r_d − P) + I，与 Q_v 取小；
 *       下限 P > Plim 时 minFlow（反转卸压），否则 0；积分限在 [−base, Qhold]。
 *       速度链路重新被选中、参考已到 Plim 且 P < Plim − REARM 时回到待命。
 * 顺序同 docs/data_deg/1210/sim_ref/sim.py：Limiter2 制动分支 + Limiter5 积分上限
 * + Limiter6 反转只在 P > Plim。返回本拍流量（已按下限 lo 取大）；
 * *selected 为压力路径本拍被选中，*reached 为对外限压标志（§4.4 第 7 条）。
 * ============================================================================ */
static HYD_REAL HYD_OutputLimiter_ApplyPressureLimitBrake(
    const HYD_OutputLimiterInput* input,
    HYD_OutputLimiterState* state,
    HYD_REAL velocityFlow,
    HYD_REAL maxFlow,
    HYD_REAL minFlow,
    HYD_BOOL* selected,
    HYD_BOOL* reached)
{
    const HYD_REAL pressure = input->actualPressure;
    const HYD_REAL limit = input->effectiveMaxPressure;
    const HYD_REAL margin = input->pressureLimitBrakeMarginBar;
    const HYD_REAL gain = input->flowToPumpSpeedGain;
    HYD_REAL kp;
    HYD_REAL ki;
    HYD_REAL dt;
    HYD_REAL td;
    HYD_REAL drivenVelocity;
    HYD_REAL rate;
    HYD_REAL screwVelocity;
    HYD_REAL reference;
    HYD_REAL referenceRate;
    HYD_REAL cap;
    HYD_REAL rateFloor;
    HYD_REAL delayed;
    HYD_REAL base;
    HYD_REAL error;
    HYD_REAL flow;
    HYD_REAL lo;
    HYD_REAL hold;
    HYD_REAL integral;
    unsigned int index;

    *selected = false;
    *reached = false;
    if (!HYD_OutputLimiter_IsFinite(pressure)) {
        /* 压力反馈无效：同现有 PI 走速度链路；回到待命，滤波重新预置 */
        state->brakePrimed = false;
        state->brakeEngaged = false;
        state->brakeReachedLatch = false;
        state->pressureLimitActive = false;
        return velocityFlow;
    }

    HYD_OutputLimiter_ResolveBrakeTuning(input, &kp, &ki, &dt);
    td = (HYD_REAL)HYD_PRESSURE_REF_DELAY_SAMPLES * dt;
    drivenVelocity = HYD_OutputLimiter_IsFinite(input->drivenVelocity)
        ? input->drivenVelocity : 0.0f;

    /* 1. 测量滤波（§4.2）：段开始后第一拍预置，Ṗ = 0 */
    if (!state->brakePrimed) {
        state->brakePrevPressure = pressure;
        state->brakeRate = 0.0f;
        state->brakeVelocity = drivenVelocity;
        state->brakePrimed = true;
    } else {
        state->brakeRate += HYD_THRESH_PRESSURE_PUSH_RATE_ALPHA *
            ((pressure - state->brakePrevPressure) / dt - state->brakeRate);
        state->brakePrevPressure = pressure;
        state->brakeVelocity += HYD_THRESH_PRESSURE_LIMIT_VEL_ALPHA *
            (drivenVelocity - state->brakeVelocity);
    }
    rate = (state->brakeRate > 0.0f) ? state->brakeRate : 0.0f;
    screwVelocity = (state->brakeVelocity > 0.0f) ? state->brakeVelocity : 0.0f;

    /* 2. 段内改了 Plim：回到待命，按新 Plim 重新判断制动点 */
    if (state->brakeEngaged && limit != state->brakeLimit) {
        state->brakeEngaged = false;
        state->brakeReachedLatch = false;
    }

    /* 3. 待命：等制动点（§4.3），段末判断推迟（§4.5） */
    if (!state->brakeEngaged) {
        HYD_REAL room = limit - pressure;
        HYD_REAL previousFlow;

        if (room > rate * td +
                   rate * rate / (2.0f * HYD_THRESH_PRESSURE_LIMIT_BRAKE_DECEL) + margin ||
            (room > margin && input->hasTargetPosition &&
             screwVelocity >= HYD_THRESH_PRESSURE_LIMIT_GUARD_MIN_VEL &&
             input->remainingStroke > 0.0f &&
             pressure + rate * input->remainingStroke / screwVelocity + margin < limit)) {
            state->pressureLimitActive = false;
            return velocityFlow;
        }

        /* 交接：参考超前 Td，延迟线第 j 格 = min(P + v·j·dt, Plim)，积分无扰接续 */
        state->brakeEngaged = true;
        state->brakeReachedLatch = false;
        state->brakeLimit = limit;
        reference = pressure + rate * td;
        state->brakeReference = (reference < limit) ? reference : limit;
        state->brakeReferenceRate = (state->brakeReference < limit) ? rate : 0.0f;
        for (index = 0U; index < (unsigned int)HYD_PRESSURE_REF_DELAY_SAMPLES; ++index) {
            HYD_REAL seed = pressure + rate * dt * (HYD_REAL)index;
            state->brakeDelay[index] = (seed < limit) ? seed : limit;
        }
        state->brakeDelayIndex = 0U;
        previousFlow = HYD_OutputLimiter_IsFinite(input->previousCommandFlow)
            ? input->previousCommandFlow : 0.0f;
        state->pressureLimitIntegral = previousFlow -
            (state->brakeReferenceRate / (input->pressureLimitKq * gain) +
             state->brakeReference / (input->ksysBarPerRpm * gain)) -
            input->velocityToFlowGain * screwVelocity;
    }

    /* 4. 参考：巡航斜率 ṙ，按 DECEL 制动到 Plim；制动曲线允许时至少 MIN_RATE */
    reference = state->brakeReference;
    referenceRate = state->brakeReferenceRate;
    cap = (limit > reference)
        ? sqrtf(2.0f * HYD_THRESH_PRESSURE_LIMIT_BRAKE_DECEL * (limit - reference)) : 0.0f;
    rateFloor = (cap < HYD_THRESH_PRESSURE_LIMIT_REF_MIN_RATE)
        ? cap : HYD_THRESH_PRESSURE_LIMIT_REF_MIN_RATE;
    if (referenceRate < rateFloor) {
        referenceRate = rateFloor;
    }
    if (referenceRate > cap) {
        referenceRate = cap;
    }
    reference += referenceRate * dt;
    if (reference >= limit) {
        reference = limit;
        referenceRate = 0.0f;
    }
    state->brakeReference = reference;
    state->brakeReferenceRate = referenceRate;

    /* 5. 延迟线：压入 r，取出 Td 前的 r_d */
    delayed = state->brakeDelay[state->brakeDelayIndex];
    state->brakeDelay[state->brakeDelayIndex] = reference;
    state->brakeDelayIndex = (HYD_UINT8)
        ((state->brakeDelayIndex + 1U) % (unsigned int)HYD_PRESSURE_REF_DELAY_SAMPLES);

    /* 6. 流量平衡前馈 + 运动前馈 + PI；下限只在 P > Plim 时放开到反转卸压 */
    base = referenceRate / (input->pressureLimitKq * gain) +
           reference / (input->ksysBarPerRpm * gain) +
           input->velocityToFlowGain * screwVelocity;
    error = delayed - pressure;
    integral = state->pressureLimitIntegral;
    flow = base + kp * error + integral;
    lo = (pressure > limit) ? minFlow : 0.0f;
    hold = limit / (input->ksysBarPerRpm * gain);

    /* 7. 与速度链路取小 */
    if (flow < velocityFlow) {
        *selected = true;
        if (!(flow <= lo && error < 0.0f)) {
            integral += ki * error * dt;
            if (integral < -base) {
                integral = -base;
            }
            if (integral > maxFlow) {
                integral = maxFlow;
            }
        }
        if (integral > hold) {
            integral = hold;
        }
        if (flow < lo) {
            flow = lo;
        }
    } else {
        flow = velocityFlow;
        integral = velocityFlow - base - kp * error;
        if (integral > hold) {
            integral = hold;
        }
        if (reference >= limit &&
            pressure < limit - HYD_THRESH_PRESSURE_LIMIT_REARM_BAR) {
            /* 负载消失：回到待命，恢复速度控制 */
            state->brakeEngaged = false;
            state->brakeReachedLatch = false;
        }
    }

    /* 8. 对外限压标志：交接后 P 曾到 Plim − REACHED，锁存到回到待命 */
    if (state->brakeEngaged &&
        pressure >= limit - HYD_THRESH_PRESSURE_LIMIT_REACHED_BAR) {
        state->brakeReachedLatch = true;
    }
    *reached = (*selected && state->brakeReachedLatch) ? true : false;
    state->pressureLimitActive = *selected;
    state->pressureLimitIntegral = integral;
    return flow;
}

/* ============================================================================
 * 软限位减速算法
 * ----------------------------------------------------------------------------
 * 当位置进入减速带（距极限 < softLimitBandMm）时，按剩余距离比例缩减输出。
 *
 * 算法：
 *   remaining = 极限位置 - 当前位置（正向）或 当前位置 - 负向极限（负向）
 *   scale = remaining / softLimitBandMm
 *   scale = clamp(scale, 0.0, 1.0)
 *
 * 关键约束：
 * - 只限制【向极限方向】的运动，不阻止【远离极限方向】的运动（允许退回）
 * - 使用电子尺位置反馈（AXIS_REF.position）
 * - strokeMm > 0 且 softLimitBandMm > 0 时才启用
 * ============================================================================ */
static HYD_REAL HYD_OutputLimiter_CalcSoftLimitScale(
    HYD_REAL actualPosition,
    HYD_REAL strokeMm,
    HYD_REAL softLimitRetractMm,
    HYD_REAL softLimitBandMm,
    HYD_MotionDirection direction)
{
    HYD_REAL remaining;
    HYD_REAL scale;

    /* 未启用软限位：不限制 */
    if (strokeMm <= 0.0 || softLimitBandMm <= 0.0) {
        return 1.0;
    }

    /* 正向运动（EXTEND）：检查是否接近 strokeMm */
    if (direction == HYD_DIRECTION_EXTEND) {
        remaining = strokeMm - actualPosition;
        if (remaining < softLimitBandMm) {
            /* 进入减速带：剩余距离越小，scale 越小 */
            scale = remaining / softLimitBandMm;
            if (scale < 0.0) scale = 0.0;
            if (scale > 1.0) scale = 1.0;
            return scale;
        }
    }

    /* 负向运动（RETRACT）：检查是否接近 softLimitRetractMm */
    if (direction == HYD_DIRECTION_RETRACT) {
        remaining = actualPosition - softLimitRetractMm;
        if (remaining < softLimitBandMm) {
            /* 进入减速带：剩余距离越小，scale 越小 */
            scale = remaining / softLimitBandMm;
            if (scale < 0.0) scale = 0.0;
            if (scale > 1.0) scale = 1.0;
            return scale;
        }
    }

    /* 未进入减速带或方向不匹配：不限制 */
    return 1.0;
}

/* 软限位诊断升级：到达极限 → WARNING → FAULT
 * 返回当前应报告的诊断码 */
static HYD_DiagnosticCode HYD_OutputLimiter_UpdateSoftLimitDiag(
    HYD_REAL softLimitScale,
    HYD_TIME currentTime,
    HYD_OutputLimiterState* state)
{
    HYD_TIME elapsed;

    /* 已升级为 FAULT：锁定 */
    if (state->softLimitFaultEscalated) {
        return HYD_DIAG_CODE_SOFT_LIMIT_VIOLATED;
    }

    /* scale <= 0 表示已到达或超出极限 */
    if (softLimitScale <= 0.0) {
        if (!state->softLimitBreachActive) {
            state->softLimitBreachActive = true;
            state->softLimitBreachStartTime = currentTime;
        }
        elapsed = currentTime - state->softLimitBreachStartTime;

        if (elapsed >= HYD_THRESH_SOFT_LIMIT_FAULT_DEBOUNCE_S) {
            state->softLimitFaultEscalated = true;
            return HYD_DIAG_CODE_SOFT_LIMIT_VIOLATED;
        }
        return HYD_DIAG_CODE_SOFT_LIMIT_REACHED;
    } else if (softLimitScale < 1.0) {
        /* 在减速带内但未到极限：报 WARNING，不计时升级 */
        state->softLimitBreachActive = false;
        return HYD_DIAG_CODE_SOFT_LIMIT_REACHED;
    } else {
        /* 正常区域：重置 */
        state->softLimitBreachActive = false;
        return HYD_DIAG_CODE_NONE;
    }
}

void HYD_OutputLimiter_ExecuteWithProtection(
    const HYD_OutputLimiterInput* input,
    HYD_OutputLimiterState* state,
    HYD_OutputLimiterOutput* output)
{
    HYD_REAL commandFlow;
    HYD_REAL pumpSpeed;
    HYD_REAL ratio;
    HYD_REAL softLimitScale;
    HYD_DiagnosticCode softLimitDiag;

    if (output == NULL) return;

    output->commandFlow = 0.0;
    output->pumpSpeed = 0.0;
    output->derated = false;
    output->pressureLimitActive = false;
    output->pressureLimitReached = false;
    output->softLimitActive = false;
    output->diagnosticCode = HYD_DIAG_CODE_NONE;

    if (input == NULL) return;

    /* --- STOP 优先：立即归零 --- */
    if (input->protectionAction == HYD_PROTECTION_ACTION_STOP) {
        return;
    }

    /* --- 输入有效性检查 --- */
    if (!HYD_OutputLimiter_IsFinite(input->requestedFlow) ||
        !HYD_OutputLimiter_IsFinite(input->requestedPumpSpeed) ||
        !HYD_OutputLimiter_IsFinite(input->flowToPumpSpeedGain) ||
        !HYD_OutputLimiter_IsFinite(input->pumpSpeedLimit) ||
        input->flowToPumpSpeedGain <= 0.0 ||
        input->pumpSpeedLimit < 0.0) {
        return;
    }

    HYD_REAL minFlow, minSpeed;
    HYD_OutputLimiter_GetLimits(input, &minFlow, &minSpeed);
    commandFlow = (input->requestedFlow > minFlow) ? input->requestedFlow : minFlow;
    pumpSpeed   = (input->requestedPumpSpeed > minSpeed) ? input->requestedPumpSpeed : minSpeed;
    /* --- 1. 现有 DERATE 逻辑（pressureCeiling 等触发） --- */
    if (input->protectionAction == HYD_PROTECTION_ACTION_DERATE) {
        ratio = HYD_OutputLimiter_ResolveDerateRatio(input->derateRatio);
        commandFlow *= ratio;
        pumpSpeed *= ratio;
        output->derated = true;
    }

    /* --- 2. 软限位减速 --- */
    softLimitScale = HYD_OutputLimiter_CalcSoftLimitScale(
        input->actualPosition, input->strokeMm,
        input->softLimitRetractMm, input->softLimitBandMm,
        input->direction);
    if (softLimitScale < 1.0f) {
        commandFlow *= softLimitScale;
        pumpSpeed *= softLimitScale;
        output->softLimitActive = true;
        output->derated = true;
    }

    /* --- 3. 限压 PI 与速度链路流量取小（spec 2026-11-26 §4.1）；
     *        制动模式启用时压力路径改走制动点交接（spec 2026-12-10 §4.1–§4.5） --- */
    {
        HYD_OutputLimiterState scratch;
        HYD_OutputLimiterState* piState = state;
        HYD_BOOL pressureSelected;
        HYD_BOOL pressureReached;
        HYD_REAL limitedFlow;
        HYD_REAL maxFlow = input->pumpSpeedLimit / input->flowToPumpSpeedGain;

        if (piState == NULL) {
            HYD_OutputLimiter_ResetState(&scratch);
            piState = &scratch;
        }
        if (HYD_OutputLimiter_IsBrakeEnabled(input)) {
            limitedFlow = HYD_OutputLimiter_ApplyPressureLimitBrake(
                input, piState, commandFlow, maxFlow, minFlow,
                &pressureSelected, &pressureReached);
        } else {
            /* 未启用：清制动状态，现有 PI 本拍从 previousCommandFlow 起算；
             * 滤波待预置，重新启用时不拿旧的上一拍压力算 Ṗ */
            if (piState->brakeEngaged) {
                piState->brakeEngaged = false;
                piState->brakeReachedLatch = false;
                piState->pressureLimitActive = false;
            }
            piState->brakePrimed = false;
            limitedFlow = HYD_OutputLimiter_ApplyPressureLimit(
                input, piState, commandFlow, maxFlow, &pressureSelected);
            pressureReached = pressureSelected;
        }
        if (pressureSelected) {
            /* 制动模式已按 lo（0 或 minFlow）取大：minFlow ≤ 0 时此处不起作用 */
            commandFlow = (limitedFlow > minFlow) ? limitedFlow : minFlow;
            pumpSpeed = commandFlow * input->flowToPumpSpeedGain;
            output->pressureLimitActive = true;
            output->softLimitActive = false;
            output->derated = true;
        }
        output->pressureLimitReached = pressureReached;
    }

    /* --- 4. 软限位诊断；段压力限幅本身不是库级故障 --- */
    if (state != NULL) {
        softLimitDiag = HYD_OutputLimiter_UpdateSoftLimitDiag(
            softLimitScale, input->currentTime, state);
        output->diagnosticCode = softLimitDiag;
    }

    /* --- 5. pumpSpeedLimit 硬裁剪（最终兜底） --- */
    {
        HYD_REAL lo = minSpeed;
        HYD_REAL hi = input->pumpSpeedLimit;
        if (pumpSpeed > hi) {
            pumpSpeed = hi;
            commandFlow = pumpSpeed / input->flowToPumpSpeedGain;
        } else if (pumpSpeed < lo) {
            pumpSpeed = lo;
            commandFlow = pumpSpeed / input->flowToPumpSpeedGain;
        }
    }

    output->commandFlow = commandFlow;
    output->pumpSpeed = pumpSpeed;
}
