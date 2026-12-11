#include "output_limiter.h"
#include <assert.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

static void assert_real_eq(HYD_REAL actual, HYD_REAL expected, HYD_REAL tolerance, const char* message) {
    if (fabs(actual - expected) > tolerance) {
        fprintf(stderr,
                "%s: expected %.6f, got %.6f (tol %.6f)\n",
                message,
                (double)expected,
                (double)actual,
                (double)tolerance);
        assert(0);
    }
}

static void test_derate_halves_flow_and_speed(void) {
    HYD_OutputLimiterInput input;
    HYD_OutputLimiterOutput output;

    memset(&input, 0, sizeof(input));
    input.requestedFlow = 12.0;
    input.requestedPumpSpeed = 1200.0;
    input.flowToPumpSpeedGain = 100.0;
    input.pumpSpeedLimit = 3000.0;
    input.protectionAction = HYD_PROTECTION_ACTION_DERATE;
    input.derateRatio = 0.5;

    HYD_OutputLimiter_Execute(&input, &output);

    assert_real_eq(output.commandFlow, 6.0, 0.001, "Derate should halve flow");
    assert_real_eq(output.pumpSpeed, 600.0, 0.001, "Derate should halve pump speed");
    assert(output.derated);
}

static void test_no_derate_preserves_outputs(void) {
    HYD_OutputLimiterInput input;
    HYD_OutputLimiterOutput output;

    memset(&input, 0, sizeof(input));
    input.requestedFlow = 8.5;
    input.requestedPumpSpeed = 850.0;
    input.flowToPumpSpeedGain = 100.0;
    input.pumpSpeedLimit = 3000.0;
    input.protectionAction = HYD_PROTECTION_ACTION_NONE;
    input.derateRatio = 0.5;

    HYD_OutputLimiter_Execute(&input, &output);

    assert_real_eq(output.commandFlow, 8.5, 0.001, "No derate should preserve flow");
    assert_real_eq(output.pumpSpeed, 850.0, 0.001, "No derate should preserve speed");
    assert(!output.derated);
}

static void test_stop_forces_safe_zero(void) {
    HYD_OutputLimiterInput input;
    HYD_OutputLimiterOutput output;

    memset(&input, 0, sizeof(input));
    input.requestedFlow = 8.5;
    input.requestedPumpSpeed = 850.0;
    input.flowToPumpSpeedGain = 100.0;
    input.pumpSpeedLimit = 3000.0;
    input.protectionAction = HYD_PROTECTION_ACTION_STOP;
    input.derateRatio = 0.5;

    HYD_OutputLimiter_Execute(&input, &output);

    assert_real_eq(output.commandFlow, 0.0, 0.001, "STOP should force zero flow");
    assert_real_eq(output.pumpSpeed, 0.0, 0.001, "STOP should force zero speed");
    assert(!output.derated);
}

static void test_invalid_ratio_uses_default_derate(void) {
    HYD_OutputLimiterInput input;
    HYD_OutputLimiterOutput output;

    memset(&input, 0, sizeof(input));
    input.requestedFlow = 20.0;
    input.requestedPumpSpeed = 2000.0;
    input.flowToPumpSpeedGain = 100.0;
    input.pumpSpeedLimit = 3000.0;
    input.protectionAction = HYD_PROTECTION_ACTION_DERATE;
    input.derateRatio = NAN;

    HYD_OutputLimiter_Execute(&input, &output);

    assert_real_eq(output.commandFlow, 10.0, 0.001, "Invalid ratio should use default flow derate");
    assert_real_eq(output.pumpSpeed, 1000.0, 0.001, "Invalid ratio should use default speed derate");
    assert(output.derated);
}

static void test_segment_derate_ratio_overrides_default(void) {
    HYD_OutputLimiterInput in;
    HYD_OutputLimiterOutput out;

    memset(&in, 0, sizeof(in));
    in.requestedFlow = 20.0;
    in.requestedPumpSpeed = 1000.0;
    in.flowToPumpSpeedGain = 50.0;
    in.pumpSpeedLimit = 5000.0;
    in.protectionAction = HYD_PROTECTION_ACTION_DERATE;

    /* derateRatio = 0 -> default 0.5 */
    in.derateRatio = 0.0;
    HYD_OutputLimiter_Execute(&in, &out);
    assert(out.derated);
    assert(fabs(out.commandFlow - 10.0) < 1e-6);
    assert(fabs(out.pumpSpeed - 500.0) < 1e-6);

    /* derateRatio = 0.3 -> 30% of requested */
    in.derateRatio = 0.3;
    HYD_OutputLimiter_Execute(&in, &out);
    assert(out.derated);
    assert(fabs(out.commandFlow - 6.0) < 1e-6);
    assert(fabs(out.pumpSpeed - 300.0) < 1e-6);

    /* derateRatio = 0.9 -> 90% (gentle derate) */
    in.derateRatio = 0.9;
    HYD_OutputLimiter_Execute(&in, &out);
    assert(out.derated);
    assert(fabs(out.commandFlow - 18.0) < 1e-6);
    assert(fabs(out.pumpSpeed - 900.0) < 1e-6);

    /* derateRatio = 1.5 (out of range) -> fall back to default 0.5 */
    in.derateRatio = 1.5;
    HYD_OutputLimiter_Execute(&in, &out);
    assert(out.derated);
    assert(fabs(out.commandFlow - 10.0) < 1e-6);

    printf("test_segment_derate_ratio_overrides_default PASSED\n");
}

static void test_soft_limit_extend_deceleration(void) {
    HYD_OutputLimiterInput input;
    HYD_OutputLimiterState state;
    HYD_OutputLimiterOutput output;

    memset(&input, 0, sizeof(input));
    memset(&state, 0, sizeof(state));

    input.requestedFlow = 80.0;
    input.requestedPumpSpeed = 1200.0;
    input.flowToPumpSpeedGain = 15.0;
    input.pumpSpeedLimit = 3000.0;
    input.protectionAction = HYD_PROTECTION_ACTION_NONE;

    /* 位置 97mm, 行程 100mm, 减速带 5mm → remaining=3, scale=3/5=0.6 */
    input.actualPosition = 97.0;
    input.strokeMm = 100.0;
    input.softLimitBandMm = 5.0;
    input.softLimitRetractMm = 0.0;
    input.direction = HYD_DIRECTION_EXTEND;
    input.effectiveMaxPressure = 0.0;
    input.currentTime = 1.0;

    HYD_OutputLimiter_ExecuteWithProtection(&input, &state, &output);

    assert(output.softLimitActive == true);
    assert(output.pressureLimitActive == false);
    /* 80.0 * 0.6 = 48.0 */
    assert_real_eq(output.commandFlow, 48.0, 0.01, "soft limit extend");
    printf("test_soft_limit_extend_deceleration PASSED\n");
}

static void test_soft_limit_does_not_block_retract(void) {
    HYD_OutputLimiterInput input;
    HYD_OutputLimiterState state;
    HYD_OutputLimiterOutput output;

    memset(&input, 0, sizeof(input));
    memset(&state, 0, sizeof(state));

    input.requestedFlow = 80.0;
    input.requestedPumpSpeed = 1200.0;
    input.flowToPumpSpeedGain = 15.0;
    input.pumpSpeedLimit = 3000.0;
    input.protectionAction = HYD_PROTECTION_ACTION_NONE;

    /* 位置 99mm（接近正向极限），但方向是 RETRACT → 不限制 */
    input.actualPosition = 99.0;
    input.strokeMm = 100.0;
    input.softLimitBandMm = 5.0;
    input.softLimitRetractMm = 0.0;
    input.direction = HYD_DIRECTION_RETRACT;
    input.effectiveMaxPressure = 0.0;
    input.currentTime = 1.0;

    HYD_OutputLimiter_ExecuteWithProtection(&input, &state, &output);

    assert(output.softLimitActive == false);
    assert_real_eq(output.commandFlow, 80.0, 0.01, "retract not blocked");
    printf("test_soft_limit_does_not_block_retract PASSED\n");
}

static void test_no_protection_when_disabled(void) {
    HYD_OutputLimiterInput input;
    HYD_OutputLimiterState state;
    HYD_OutputLimiterOutput output;

    memset(&input, 0, sizeof(input));
    HYD_OutputLimiter_ResetState(&state);

    input.requestedFlow = 100.0;
    input.requestedPumpSpeed = 1500.0;
    input.flowToPumpSpeedGain = 15.0;
    input.pumpSpeedLimit = 3000.0;
    input.protectionAction = HYD_PROTECTION_ACTION_NONE;

    /* 两者都为 0：不启用任何保护 */
    input.effectiveMaxPressure = 0.0;
    input.strokeMm = 0.0;
    input.actualPressure = 999.0;
    input.currentTime = 1.0;

    HYD_OutputLimiter_ExecuteWithProtection(&input, &state, &output);

    assert(output.pressureLimitActive == false);
    assert(output.softLimitActive == false);
    assert_real_eq(output.commandFlow, 100.0, 0.01, "backward compat");
    printf("test_no_protection_when_disabled PASSED\n");
}

static void test_allow_negative_flow_passes_negative_input(void) {
    HYD_OutputLimiterInput input;
    HYD_OutputLimiterOutput output;

    memset(&input, 0, sizeof(input));
    input.requestedFlow = -1.0;
    input.requestedPumpSpeed = -100.0;
    input.flowToPumpSpeedGain = 100.0;
    input.pumpSpeedLimit = 3000.0;
    input.protectionAction = HYD_PROTECTION_ACTION_NONE;
    input.allowNegativeFlow = true;

    HYD_OutputLimiter_Execute(&input, &output);

    /* -1.0 > minFlow(-30), -100.0 > minSpeed(-3000) -> 原值通过 */
    assert_real_eq(output.commandFlow, -1.0, 0.001, "negative flow should pass");
    assert_real_eq(output.pumpSpeed, -100.0, 0.001, "negative speed should pass");
    printf("test_allow_negative_flow_passes_negative_input PASSED\n");
}

static void test_allow_negative_flow_clamps_to_min(void) {
    HYD_OutputLimiterInput input;
    HYD_OutputLimiterOutput output;
    HYD_REAL minSpeed, minFlow;

    memset(&input, 0, sizeof(input));
    input.requestedFlow = -40.0;
    input.requestedPumpSpeed = -4000.0;
    input.flowToPumpSpeedGain = 100.0;
    input.pumpSpeedLimit = 3000.0;
    input.protectionAction = HYD_PROTECTION_ACTION_NONE;
    input.allowNegativeFlow = true;

    /* 计算期望下限 */
    minSpeed = -input.pumpSpeedLimit;  /* -3000.0 */
    minFlow  = minSpeed / input.flowToPumpSpeedGain; /* -30.0 */

    HYD_OutputLimiter_Execute(&input, &output);

    assert_real_eq(output.commandFlow, minFlow, 0.001, "flow should clamp to minFlow");
    assert_real_eq(output.pumpSpeed, minSpeed, 0.001, "speed should clamp to minSpeed");
    printf("test_allow_negative_flow_clamps_to_min PASSED\n");
}

static void test_allow_negative_flow_false_clamps_to_zero(void) {
    HYD_OutputLimiterInput input;
    HYD_OutputLimiterOutput output;

    memset(&input, 0, sizeof(input));
    input.requestedFlow = -5.0;
    input.requestedPumpSpeed = -500.0;
    input.flowToPumpSpeedGain = 100.0;
    input.pumpSpeedLimit = 3000.0;
    input.protectionAction = HYD_PROTECTION_ACTION_NONE;
    input.allowNegativeFlow = false;

    HYD_OutputLimiter_Execute(&input, &output);

    assert_real_eq(output.commandFlow, 0.0, 0.001, "negative flow should clamp to 0");
    assert_real_eq(output.pumpSpeed, 0.0, 0.001, "negative speed should clamp to 0");
    printf("test_allow_negative_flow_false_clamps_to_zero PASSED\n");
}

/* 限压 PI（spec 2026-11-26 §4.1）公共输入：G = 20 rpm/(L/min)，泵 1700 rpm → Qmax 85 L/min，
 * Q_v = 50 L/min，Plim = 140 bar，参数 40/41 = 0 → 默认 Kp 1.0、Ki 16，dt = 1 ms。 */
static void init_pressure_limit_input(HYD_OutputLimiterInput* input) {
    memset(input, 0, sizeof(*input));
    input->requestedFlow = 50.0f;
    input->requestedPumpSpeed = 1000.0f;
    input->flowToPumpSpeedGain = 20.0f;
    input->pumpSpeedLimit = 1700.0f;
    input->protectionAction = HYD_PROTECTION_ACTION_NONE;
    input->effectiveMaxPressure = 140.0f;
    input->previousCommandFlow = 50.0f;
    input->deltaTime = 0.001f;
    input->currentTime = 1.0f;
}

static void test_pressure_limit_not_selected_below_limit(void) {
    HYD_OutputLimiterInput input;
    HYD_OutputLimiterState state;
    HYD_OutputLimiterOutput output;

    init_pressure_limit_input(&input);
    HYD_OutputLimiter_ResetState(&state);
    input.actualPressure = 100.0f;   /* Q_p = 1.0·40 + 50 = 90 > Q_v */

    HYD_OutputLimiter_ExecuteWithProtection(&input, &state, &output);

    assert(output.pressureLimitActive == false);
    assert(output.derated == false);
    assert_real_eq(output.commandFlow, 50.0f, 1e-4f, "below limit keeps Q_v");
    assert_real_eq(output.pumpSpeed, 1000.0f, 1e-3f, "below limit keeps pump speed");
    printf("test_pressure_limit_not_selected_below_limit PASSED\n");
}

static void test_pressure_limit_takes_over_before_limit_when_flow_rises(void) {
    HYD_OutputLimiterInput input;
    HYD_OutputLimiterState state;
    HYD_OutputLimiterOutput output;

    init_pressure_limit_input(&input);
    HYD_OutputLimiter_ResetState(&state);
    input.previousCommandFlow = 30.0f;  /* 上一拍 30，本拍 Q_v 50 */
    input.actualPressure = 135.0f;      /* Q_p = 1.0·5 + 30 = 35 < 50 */

    HYD_OutputLimiter_ExecuteWithProtection(&input, &state, &output);

    assert(output.pressureLimitActive == true);
    assert_real_eq(output.commandFlow, 35.0f, 1e-4f, "rise limited to previous flow + Kp*e");
    assert_real_eq(output.pumpSpeed, 700.0f, 1e-3f, "pump speed follows limited flow");
    assert_real_eq(state.pressureLimitIntegral, 30.08f, 1e-4f, "integral = 30 + 16*5*0.001");
    printf("test_pressure_limit_takes_over_before_limit_when_flow_rises PASSED\n");
}

static void test_pressure_limit_over_limit_reduces_flow_with_integral(void) {
    HYD_OutputLimiterInput input;
    HYD_OutputLimiterState state;
    HYD_OutputLimiterOutput output;

    init_pressure_limit_input(&input);
    HYD_OutputLimiter_ResetState(&state);
    input.actualPressure = 150.0f;      /* Q_p = −10 + 50 = 40 */

    HYD_OutputLimiter_ExecuteWithProtection(&input, &state, &output);
    assert(output.pressureLimitActive == true);
    assert(output.diagnosticCode == HYD_DIAG_CODE_NONE);
    assert_real_eq(output.commandFlow, 40.0f, 1e-4f, "first over-limit scan");
    assert_real_eq(state.pressureLimitIntegral, 49.84f, 1e-4f, "integral = 50 − 16*10*0.001");

    /* 第二拍：沿用自身积分，不再取 previousCommandFlow */
    input.previousCommandFlow = 40.0f;
    input.currentTime = 1.001f;
    HYD_OutputLimiter_ExecuteWithProtection(&input, &state, &output);
    assert_real_eq(output.commandFlow, 39.84f, 1e-4f, "second scan uses own integral");
    printf("test_pressure_limit_over_limit_reduces_flow_with_integral PASSED\n");
}

static void test_pressure_limit_output_never_negative(void) {
    HYD_OutputLimiterInput input;
    HYD_OutputLimiterState state;
    HYD_OutputLimiterOutput output;

    init_pressure_limit_input(&input);
    HYD_OutputLimiter_ResetState(&state);
    input.actualPressure = 300.0f;      /* Q_p = −160 + 50 = −110 */

    HYD_OutputLimiter_ExecuteWithProtection(&input, &state, &output);

    assert(output.pressureLimitActive == true);
    assert_real_eq(output.commandFlow, 0.0f, 1e-6f, "motion segment flow never negative");
    assert_real_eq(output.pumpSpeed, 0.0f, 1e-6f, "motion segment pump speed never negative");
    assert_real_eq(state.pressureLimitIntegral, 47.44f, 1e-4f, "integral = 50 − 16*160*0.001");
    printf("test_pressure_limit_output_never_negative PASSED\n");
}

static void test_pressure_limit_uses_configured_gains(void) {
    HYD_OutputLimiterInput input;
    HYD_OutputLimiterState state;
    HYD_OutputLimiterOutput output;

    init_pressure_limit_input(&input);
    HYD_OutputLimiter_ResetState(&state);
    input.pressureLimitKp = 2.0f;
    input.pressureLimitKi = 32.0f;
    input.actualPressure = 150.0f;      /* Q_p = 2·(−10) + 50 = 30 */

    HYD_OutputLimiter_ExecuteWithProtection(&input, &state, &output);

    assert_real_eq(output.commandFlow, 30.0f, 1e-4f, "configured Kp");
    assert_real_eq(state.pressureLimitIntegral, 49.68f, 1e-4f, "configured Ki");
    printf("test_pressure_limit_uses_configured_gains PASSED\n");
}

/* 积分对象 dP/dt = Kq_f·(Q − P/R_f)，Kq_f = 64 bar/s/(L/min)，R_f = 104 bar/(L/min)，
 * 执行流量滞后一拍。Q_v = 10 L/min 堵转（油阀全关），默认增益。 */
static void test_pressure_limit_closed_loop_settles_at_limit_and_releases(void) {
    HYD_OutputLimiterInput input;
    HYD_OutputLimiterState state;
    HYD_OutputLimiterOutput output;
    HYD_REAL pressure = 60.0f;
    HYD_REAL applied = 10.0f;
    HYD_REAL peak = 0.0f;
    HYD_REAL previous;
    int step;

    init_pressure_limit_input(&input);
    HYD_OutputLimiter_ResetState(&state);
    input.requestedFlow = 10.0f;
    input.requestedPumpSpeed = 200.0f;
    input.previousCommandFlow = 10.0f;

    for (step = 0; step < 2000; ++step) {
        input.actualPressure = pressure;
        input.currentTime = 1.0f + 0.001f * (HYD_REAL)step;
        HYD_OutputLimiter_ExecuteWithProtection(&input, &state, &output);
        pressure += 64.0f * (applied - pressure / 104.0f) * 0.001f;
        applied = output.commandFlow;
        input.previousCommandFlow = output.commandFlow;
        if (pressure > peak) {
            peak = pressure;
        }
    }
    assert(output.pressureLimitActive == true);
    assert(fabs(pressure - 140.0f) < 0.5f);
    assert(peak < 154.0f);

    /* 负载下降：压力以 200 bar/s 降到 100 bar 并保持，流量连续回升到 Q_v，
     * 单拍增量不超过 Kp·|ΔP| + Ki·e·dt。 */
    previous = output.commandFlow;
    for (step = 0; step < 300; ++step) {
        HYD_REAL lastPressure = pressure;
        pressure = (pressure - 0.2f > 100.0f) ? pressure - 0.2f : 100.0f;
        input.actualPressure = pressure;
        HYD_OutputLimiter_ExecuteWithProtection(&input, &state, &output);
        assert(output.commandFlow >= previous - 1e-5f);
        assert(output.commandFlow - previous <=
               1.0f * (lastPressure - pressure) + 16.0f * (140.0f - pressure) * 0.001f + 1e-4f);
        previous = output.commandFlow;
        input.previousCommandFlow = output.commandFlow;
    }
    assert(output.pressureLimitActive == false);
    assert_real_eq(output.commandFlow, 10.0f, 1e-4f, "released back to Q_v");
    printf("test_pressure_limit_closed_loop_settles_at_limit_and_releases PASSED (peak %.2f bar)\n",
           (double)peak);
}

static void test_pressure_limit_and_soft_limit_take_minimum(void) {
    HYD_OutputLimiterInput input;
    HYD_OutputLimiterState state;
    HYD_OutputLimiterOutput output;

    /* 软限位：remaining 2 / band 5 → Q_v = 50 × 0.4 = 20 */
    init_pressure_limit_input(&input);
    HYD_OutputLimiter_ResetState(&state);
    input.actualPosition = 98.0f;
    input.strokeMm = 100.0f;
    input.softLimitBandMm = 5.0f;
    input.direction = HYD_DIRECTION_EXTEND;

    /* 压力 145：Q_p = −5 + 50 = 45 > 20 → 软限位决定输出 */
    input.actualPressure = 145.0f;
    HYD_OutputLimiter_ExecuteWithProtection(&input, &state, &output);
    assert(output.softLimitActive == true);
    assert(output.pressureLimitActive == false);
    assert_real_eq(output.commandFlow, 20.0f, 1e-4f, "soft limit wins");

    /* 压力 180：Q_p = −40 + 50 = 10 < 20 → 限压决定输出 */
    HYD_OutputLimiter_ResetState(&state);
    input.actualPressure = 180.0f;
    HYD_OutputLimiter_ExecuteWithProtection(&input, &state, &output);
    assert(output.softLimitActive == false);
    assert(output.pressureLimitActive == true);
    assert_real_eq(output.commandFlow, 10.0f, 1e-4f, "pressure limit wins");
    printf("test_pressure_limit_and_soft_limit_take_minimum PASSED\n");
}

/* ============================================================================
 * 现版本限压器金标准（spec 2026-12-10 §6：参数 46 = 0 时与现版本逐拍一致）
 * ----------------------------------------------------------------------------
 * 积分对象同 test_pressure_limit_closed_loop_settles_at_limit_and_releases：
 * dP/dt = Kq_f·(Q − P/R_f)，Kq_f 64，R_f 104，执行流量滞后一拍，初始 60 bar，
 * init_pressure_limit_input 默认增益。共 3000 拍：
 *   0–99       Q_v 由 0 斜坡升到 50，之后保持：压力在流量上升中到达 Plim，PI 接管，
 *              深度超调使输出触底 0、积分夹 0，随后回落稳在 140
 *   600 起     Q_v 降到 10（堵转），PI 继续稳在 140
 *   1800 起    压力按 0.2 bar/拍降到 100 并保持（负载下降），释放回速度链路
 *   2400–2599  软限位 strokeMm 100、band 5、位置 98、EXTEND：Q_v × 0.4，软限位胜出
 *   2700–2799  protectionAction = DERATE（默认比例 0.5）
 * 压力反馈叠加 ±0.3 bar 的 LCG 噪声（固定种子）。每拍对输出做 FNV-1a 32 位哈希。
 * 哈希在改动前的限压器上测得。
 * ============================================================================ */
#define HYD_LIMITER_GOLDEN_HASH 0xaf2daa49u

/* 场景覆盖计数，每次 run_golden_sequence 开始时清零 */
typedef struct {
    int takeover;        /* pressureLimitActive 上升沿 */
    int integralAtZero;  /* 选中且积分夹在 0 */
    int release;         /* pressureLimitActive 下降沿 */
    int softLimitWins;   /* softLimitActive 为真 */
    int derate;          /* DERATE 期间 derated 为真 */
} HYD_GoldenCoverage;

static HYD_GoldenCoverage g_goldenCoverage;

/* 每拍 pressureLimitReached != pressureLimitActive 的拍数（spec 2026-12-10 §4.4 第 7 条：
 * 非制动模式下两者恒等）。每次 run_golden_sequence 开始时清零。 */
static int g_reachedMismatch;

/* Numerical Recipes 32 位 LCG，取高 24 位映射到 [−0.3, 0.3) bar */
static HYD_REAL golden_noise(uint32_t* seed) {
    *seed = *seed * 1664525u + 1013904223u;
    return ((HYD_REAL)(*seed >> 8) / 16777216.0f * 2.0f - 1.0f) * 0.3f;
}

/* 本拍记录：commandFlow、pumpSpeed 的字节，三个标志各 1 字节，(int)diagnosticCode 的字节 */
static uint32_t golden_hash_scan(uint32_t hash, const HYD_OutputLimiterOutput* output) {
    unsigned char record[2u * sizeof(HYD_REAL) + 3u + sizeof(int)];
    unsigned char* flags = &record[2u * sizeof(HYD_REAL)];
    int code = (int)output->diagnosticCode;
    size_t i;

    memcpy(&record[0], &output->commandFlow, sizeof(HYD_REAL));
    memcpy(&record[sizeof(HYD_REAL)], &output->pumpSpeed, sizeof(HYD_REAL));
    flags[0] = output->pressureLimitActive ? 1u : 0u;
    flags[1] = output->softLimitActive ? 1u : 0u;
    flags[2] = output->derated ? 1u : 0u;
    memcpy(&flags[3], &code, sizeof(code));
    for (i = 0; i < sizeof(record); ++i) {
        hash ^= record[i];
        hash *= 16777619u;  /* FNV-1a 32 位素数 */
    }
    return hash;
}

/* fill 非空时每拍在组装完输入后、执行限压器前调用一次 */
static uint32_t run_golden_sequence(void (*fill)(HYD_OutputLimiterInput*)) {
    HYD_OutputLimiterInput input;
    HYD_OutputLimiterState state;
    HYD_OutputLimiterOutput output;
    HYD_REAL pressure = 60.0f;
    HYD_REAL applied = 0.0f;
    HYD_BOOL wasActive = false;
    uint32_t seed = 20261210u;
    uint32_t hash = 2166136261u;  /* FNV-1a 32 位偏移基 */
    int step;

    memset(&g_goldenCoverage, 0, sizeof(g_goldenCoverage));
    g_reachedMismatch = 0;
    HYD_OutputLimiter_ResetState(&state);

    for (step = 0; step < 3000; ++step) {
        HYD_REAL velocityFlow = (step < 100) ? 0.5f * (HYD_REAL)step : 50.0f;

        if (step >= 600) {
            velocityFlow = 10.0f;
        }
        if (step >= 1800) {
            pressure = (pressure - 0.2f > 100.0f) ? pressure - 0.2f : 100.0f;
        }

        init_pressure_limit_input(&input);
        input.requestedFlow = velocityFlow;
        input.requestedPumpSpeed = velocityFlow * input.flowToPumpSpeedGain;
        input.previousCommandFlow = applied;
        input.actualPressure = pressure + golden_noise(&seed);
        input.currentTime = 1.0f + 0.001f * (HYD_REAL)step;
        if (step >= 2400 && step < 2600) {
            input.actualPosition = 98.0f;
            input.strokeMm = 100.0f;
            input.softLimitBandMm = 5.0f;
            input.direction = HYD_DIRECTION_EXTEND;
        }
        if (step >= 2700 && step < 2800) {
            input.protectionAction = HYD_PROTECTION_ACTION_DERATE;
        }
        if (fill != NULL) {
            fill(&input);
        }

        HYD_OutputLimiter_ExecuteWithProtection(&input, &state, &output);
        hash = golden_hash_scan(hash, &output);

        if (output.pressureLimitActive && !wasActive) {
            g_goldenCoverage.takeover++;
        }
        if (!output.pressureLimitActive && wasActive) {
            g_goldenCoverage.release++;
        }
        if (output.pressureLimitActive && state.pressureLimitIntegral == 0.0f) {
            g_goldenCoverage.integralAtZero++;
        }
        if (output.softLimitActive) {
            g_goldenCoverage.softLimitWins++;
        }
        if (output.derated && input.protectionAction == HYD_PROTECTION_ACTION_DERATE) {
            g_goldenCoverage.derate++;
        }
        if (output.pressureLimitReached != output.pressureLimitActive) {
            g_reachedMismatch++;
        }
        wasActive = output.pressureLimitActive;

        /* 1800 拍前压力由积分对象给出（用上一拍执行流量）；之后由负载下降规定 */
        if (step < 1800) {
            pressure += 64.0f * (applied - pressure / 104.0f) * 0.001f;
        }
        applied = output.commandFlow;
    }
    return hash;
}

static void test_pressure_limit_golden_sequence(void) {
    uint32_t hash = run_golden_sequence(NULL);

    printf("golden hash 0x%08x\n", (unsigned int)hash);
    fflush(stdout);  /* 哈希不符时 assert 中止前也能看到实测值 */
    assert(g_goldenCoverage.takeover > 0);
    assert(g_goldenCoverage.integralAtZero > 0);
    assert(g_goldenCoverage.release > 0);
    assert(g_goldenCoverage.softLimitWins > 0);
    assert(g_goldenCoverage.derate > 0);
    assert(g_reachedMismatch == 0);
#if HYD_REAL_PRECISION_FLOAT
    assert(run_golden_sequence(NULL) == HYD_LIMITER_GOLDEN_HASH);
#endif
    printf("test_pressure_limit_golden_sequence PASSED "
           "(takeover %d, integral at 0 %d, release %d, soft limit %d, derate %d)\n",
           g_goldenCoverage.takeover, g_goldenCoverage.integralAtZero,
           g_goldenCoverage.release, g_goldenCoverage.softLimitWins,
           g_goldenCoverage.derate);
}

/* ============================================================================
 * 限压制动点交接（spec 2026-12-10 §4.3–§4.5、§6）
 * ============================================================================ */

/* 公共输入：init_pressure_limit_input（G 20、Plim 140、Q_v 50、dt 1 ms）基础上
 * M 6、Kq 0.85、ksys 3.8、Kv 1.028、vs 30、minimumFlow −15、Kp 0.3、Ki 2.2。
 * Td 12 ms、DECEL 8000：D(200) = 2.4 + 2.5 + 6 = 10.9 bar；Qhold = 140/(3.8·20) = 1.842 L/min。 */
static void init_brake_input(HYD_OutputLimiterInput* input) {
    init_pressure_limit_input(input);
    input->pressureLimitBrakeMarginBar = 6.0f;
    input->pressureLimitKq = 0.85f;
    input->ksysBarPerRpm = 3.8f;
    input->velocityToFlowGain = 1.028f;
    input->drivenVelocity = 30.0f;
    input->minimumFlow = -15.0f;
    input->pressureLimitKp = 0.3f;
    input->pressureLimitKi = 2.2f;
}

/* 新字段全部填上，只有 margin = 0（制动模式不启用）；不动 minimumFlow。无跨拍状态。 */
static void fill_brake_fields_margin_zero(HYD_OutputLimiterInput* input) {
    input->pressureLimitBrakeMarginBar = 0.0f;
    input->pressureLimitKq = 0.85f;
    input->ksysBarPerRpm = 3.8f;
    input->velocityToFlowGain = 1.028f;
    input->drivenVelocity = 30.0f;
    input->hasTargetPosition = true;
    input->remainingStroke = 10.0f;
}

/* P 以 0.2 bar/拍从 60 爬升（Ṗ 收敛到 200 bar/s），直到交接，返回交接拍的 P。
 * 交接前每拍：未交接、未选中、输出 Q_v。 */
static HYD_REAL brake_ramp_until_handover(HYD_OutputLimiterInput* input,
                                          HYD_OutputLimiterState* state,
                                          HYD_OutputLimiterOutput* output) {
    int step;

    HYD_OutputLimiter_ResetState(state);
    for (step = 0; step < 500; ++step) {
        input->actualPressure = 60.0f + 0.2f * (HYD_REAL)step;
        HYD_OutputLimiter_ExecuteWithProtection(input, state, output);
        if (state->brakeEngaged) {
            return input->actualPressure;
        }
        assert(output->pressureLimitActive == false);
        assert(output->pressureLimitReached == false);
        assert(output->commandFlow == input->requestedFlow);
    }
    assert(0 && "no handover below 160 bar");
    return 0.0f;
}

/* 1. 参数 46 = 0 逐拍一致；新字段填满但 margin = 0 也一致；非制动模式下 reached ≡ active */
static void test_brake_off_matches_golden_sequence(void) {
    uint32_t hash = run_golden_sequence(fill_brake_fields_margin_zero);

    assert(g_goldenCoverage.takeover > 0);
    assert(g_reachedMismatch == 0);
#if HYD_REAL_PRECISION_FLOAT
    assert(hash == HYD_LIMITER_GOLDEN_HASH);
    assert(run_golden_sequence(NULL) == HYD_LIMITER_GOLDEN_HASH);
    assert(g_reachedMismatch == 0);
#else
    (void)hash;
#endif
    printf("test_brake_off_matches_golden_sequence PASSED\n");
}

/* 2. 启用条件（§4.1）任一缺失 → 现有 PI，逐拍与不填制动字段时相同 */
static void test_brake_disabled_when_any_condition_missing(void) {
    HYD_OutputLimiterInput bad;
    int which;

    init_brake_input(&bad);
    assert(HYD_OutputLimiter_IsBrakeEnabled(&bad));
    assert(!HYD_OutputLimiter_IsBrakeEnabled(NULL));
    bad.pressureLimitBrakeMarginBar = -6.0f;
    assert(!HYD_OutputLimiter_IsBrakeEnabled(&bad));
    bad.pressureLimitBrakeMarginBar = NAN;
    assert(!HYD_OutputLimiter_IsBrakeEnabled(&bad));
    bad.pressureLimitBrakeMarginBar = INFINITY;
    assert(!HYD_OutputLimiter_IsBrakeEnabled(&bad));

    for (which = 0; which < 5; ++which) {
        HYD_OutputLimiterInput brake;   /* 制动字段填满，缺一项 */
        HYD_OutputLimiterInput plain;   /* 制动字段全 0 */
        HYD_OutputLimiterState brakeState;
        HYD_OutputLimiterState plainState;
        HYD_OutputLimiterOutput brakeOut;
        HYD_OutputLimiterOutput plainOut;
        int selectedScans = 0;
        int step;

        init_brake_input(&brake);
        brake.hasTargetPosition = true;
        brake.remainingStroke = 10.0f;
        switch (which) {
        case 0: brake.pressureLimitBrakeMarginBar = 0.0f; break;
        case 1: brake.pressureLimitKq = 0.0f; break;
        case 2: brake.ksysBarPerRpm = 0.0f; break;
        case 3: brake.velocityToFlowGain = 0.0f; break;
        default: brake.effectiveMaxPressure = 0.0f; break;
        }
        assert(!HYD_OutputLimiter_IsBrakeEnabled(&brake));

        plain = brake;
        plain.pressureLimitBrakeMarginBar = 0.0f;
        plain.pressureLimitKq = 0.0f;
        plain.ksysBarPerRpm = 0.0f;
        plain.velocityToFlowGain = 0.0f;
        plain.drivenVelocity = 0.0f;
        plain.hasTargetPosition = false;
        plain.remainingStroke = 0.0f;
        HYD_OutputLimiter_ResetState(&brakeState);
        HYD_OutputLimiter_ResetState(&plainState);

        /* P 以 0.2 bar/拍从 100 升到 160 后保持：现有 PI 在 140 附近接管 */
        for (step = 0; step < 600; ++step) {
            HYD_REAL pressure = 100.0f + 0.2f * (HYD_REAL)step;

            brake.actualPressure = (pressure < 160.0f) ? pressure : 160.0f;
            plain.actualPressure = brake.actualPressure;
            HYD_OutputLimiter_ExecuteWithProtection(&brake, &brakeState, &brakeOut);
            HYD_OutputLimiter_ExecuteWithProtection(&plain, &plainState, &plainOut);
            assert(brakeOut.commandFlow == plainOut.commandFlow);
            assert(brakeOut.pumpSpeed == plainOut.pumpSpeed);
            assert(brakeOut.pressureLimitActive == plainOut.pressureLimitActive);
            assert(brakeOut.pressureLimitReached == brakeOut.pressureLimitActive);
            assert(brakeOut.derated == plainOut.derated);
            assert(brakeState.pressureLimitIntegral == plainState.pressureLimitIntegral);
            assert(!brakeState.brakeEngaged);
            if (brakeOut.pressureLimitActive) {
                selectedScans++;
            }
            brake.previousCommandFlow = plainOut.commandFlow;
            plain.previousCommandFlow = plainOut.commandFlow;
        }
        assert((which < 4) ? (selectedScans > 0) : (selectedScans == 0));
    }
    printf("test_brake_disabled_when_any_condition_missing PASSED\n");
}

/* 3. 待命到 Plim − P ≤ D(v)：D(200) = 10.9 → P ≥ 129.1 才交接 */
static void test_brake_waits_until_braking_point(void) {
    HYD_OutputLimiterInput input;
    HYD_OutputLimiterState state;
    HYD_OutputLimiterOutput output;
    HYD_REAL handover;

    init_brake_input(&input);
    handover = brake_ramp_until_handover(&input, &state, &output);
    /* 交接前每拍都未交接（P < handover）。P 129.0 时 room 11.0 > D 10.9，129.2 时 10.8 ≤ 10.9 */
    assert(handover > 129.1f && handover <= 129.3f);
    assert_real_eq(state.brakeRate, 200.0f, 0.1f, "pressure rate converged to 200 bar/s");
    printf("test_brake_waits_until_braking_point PASSED (handover at %.2f bar)\n",
           (double)handover);
}

/* 4. 交接拍无扰：输出 = 上一拍流量；参考超前 Td 并走一拍；延迟线沿实测斜率预置 */
static void test_brake_handover_is_bumpless_and_seeds_delay_line(void) {
    HYD_OutputLimiterInput input;
    HYD_OutputLimiterState state;
    HYD_OutputLimiterOutput output;
    HYD_REAL handover;
    HYD_REAL lead;

    init_brake_input(&input);
    input.previousCommandFlow = 40.0f;
    handover = brake_ramp_until_handover(&input, &state, &output);
    lead = handover + 200.0f * 0.012f;

    assert(output.pressureLimitActive == true);
    assert(output.pressureLimitReached == false);
    assert(fabsf(output.commandFlow - 40.0f) <= 0.05f);
    assert_real_eq(state.brakeReference, ((lead < 140.0f) ? lead : 140.0f) + 200.0f * 0.001f,
                   1e-3f, "reference = min(P_h + v*Td, Plim) + v*dt");
    assert_real_eq(state.brakeDelay[5], handover + 200.0f * 0.005f, 1e-3f,
                   "delay cell 5 = P_h + v*5*dt");
    assert(state.brakeDelay[0] == state.brakeReference);  /* 最旧一格（P_h）已取出，换成本拍 r */
    assert(state.brakeDelayIndex == 1U);
    printf("test_brake_handover_is_bumpless_and_seeds_delay_line PASSED\n");
}

/* 5. 下限：P ≤ Plim 时 0，P > Plim 时 minFlow（反转卸压 −15 L/min） */
static void test_brake_floor_zero_below_limit_and_relief_above(void) {
    HYD_OutputLimiterInput input;
    HYD_OutputLimiterState state;
    HYD_OutputLimiterOutput output;

    init_brake_input(&input);
    input.drivenVelocity = 0.0f;
    input.previousCommandFlow = 0.0f;
    input.pressureLimitKp = 5.0f;
    HYD_OutputLimiter_ResetState(&state);

    /* 首拍 P 134.5：v = 0，Plim − P = 5.5 ≤ M，交接 */
    input.actualPressure = 134.5f;
    HYD_OutputLimiter_ExecuteWithProtection(&input, &state, &output);
    assert(state.brakeEngaged);
    assert(output.pressureLimitActive);

    input.actualPressure = 139.9f;
    HYD_OutputLimiter_ExecuteWithProtection(&input, &state, &output);
    assert(output.pressureLimitActive);
    assert(output.commandFlow == 0.0f);
    assert(output.pumpSpeed == 0.0f);

    input.actualPressure = 140.0f;  /* 反转下限要求 P 严格大于 Plim */
    HYD_OutputLimiter_ExecuteWithProtection(&input, &state, &output);
    assert(output.commandFlow == 0.0f);
    assert(output.pumpSpeed == 0.0f);

    input.actualPressure = 145.0f;
    HYD_OutputLimiter_ExecuteWithProtection(&input, &state, &output);
    assert(output.pressureLimitActive);
    assert(output.commandFlow == -15.0f);
    assert(output.pumpSpeed == -300.0f);
    printf("test_brake_floor_zero_below_limit_and_relief_above PASSED\n");
}

/* 6. 积分限在 [−base, Qhold]，两端都能到达（参考到 Plim 后 base = Qhold + Kv·vs） */
static void test_brake_integral_limits(void) {
    const HYD_REAL hold = 140.0f / (3.8f * 20.0f);
    const HYD_REAL base = hold + 1.028f * 30.0f;
    HYD_OutputLimiterInput input;
    HYD_OutputLimiterState state;
    HYD_OutputLimiterOutput output;
    int step;

    init_brake_input(&input);
    HYD_OutputLimiter_ResetState(&state);
    input.actualPressure = 134.5f;  /* 首拍交接 */
    HYD_OutputLimiter_ExecuteWithProtection(&input, &state, &output);
    assert(state.brakeEngaged);

    /* P 145 高于参考：P > Plim 时下限 −15，输出不触底，积分一直向下积 */
    input.actualPressure = 145.0f;
    for (step = 0; step < 6000; ++step) {
        HYD_OutputLimiter_ExecuteWithProtection(&input, &state, &output);
        assert(state.brakeEngaged);
        assert(output.pressureLimitActive);
        assert(state.pressureLimitIntegral <= hold + 1e-6f);
        if (state.brakeReferenceRate == 0.0f) {
            assert(state.pressureLimitIntegral >= -base - 1e-4f);
        }
    }
    assert(state.brakeReference == 140.0f);
    assert_real_eq(state.pressureLimitIntegral, -base, 1e-3f, "integral reaches -base");

    /* P 130 低于参考：积分向上积到 Qhold 为止 */
    input.actualPressure = 130.0f;
    for (step = 0; step < 4000; ++step) {
        HYD_OutputLimiter_ExecuteWithProtection(&input, &state, &output);
        assert(state.brakeEngaged);
        assert(output.pressureLimitActive);
        assert(state.pressureLimitIntegral <= hold + 1e-6f);
    }
    assert_real_eq(state.pressureLimitIntegral, hold, 1e-3f, "integral reaches Qhold");
    printf("test_brake_integral_limits PASSED\n");
}

/* 7. 段末判断（§4.5）：按位置切段前到不了 Plim 时推迟；Plim − M 兜底 */
static HYD_REAL brake_handover_pressure(HYD_REAL drivenVelocity,
                                        HYD_BOOL hasTargetPosition,
                                        HYD_REAL remainingStroke) {
    HYD_OutputLimiterInput input;
    HYD_OutputLimiterState state;
    HYD_OutputLimiterOutput output;

    init_brake_input(&input);
    input.drivenVelocity = drivenVelocity;
    input.hasTargetPosition = hasTargetPosition;
    input.remainingStroke = remainingStroke;
    return brake_ramp_until_handover(&input, &state, &output);
}

static void test_brake_segment_end_guard(void) {
    HYD_REAL normal = brake_handover_pressure(30.0f, false, 0.0f);
    HYD_REAL guarded = brake_handover_pressure(30.0f, true, 0.2f);

    assert(normal >= 129.0f && normal <= 129.3f);
    /* P + 200·0.2/30 + 6 < 140 ⇔ P < 132.67：推迟到网格上的 132.8。上限 133 低于
     * Plim − M = 134，兜底交接不会掩盖段末判断里 v·s/vs 或 M 的符号错误 */
    assert(guarded > 132.5f && guarded <= 133.0f);
    assert(brake_handover_pressure(30.0f, false, 0.2f) == normal);
    assert(brake_handover_pressure(30.0f, true, 0.0f) == normal);
    assert(brake_handover_pressure(30.0f, true, -1.0f) == normal);
    /* vs 0.5 < GUARD_MIN_VEL：不推迟（否则 P + 200·0.001/0.5 + 6 < 140 推迟到 133.6） */
    assert(brake_handover_pressure(0.5f, true, 0.001f) == normal);
    printf("test_brake_segment_end_guard PASSED (guarded handover at %.2f bar)\n",
           (double)guarded);
}

/* 8. 负载消失：速度链路重新被选中、参考已到 Plim、P < Plim − REARM → 回到待命，锁存清零；
 *    负载重新出现后第二次交接，P < Plim − 2 时对外标志不得沿用上一次的锁存 */
static void test_brake_rearm_when_load_releases(void) {
    HYD_OutputLimiterInput input;
    HYD_OutputLimiterState state;
    HYD_OutputLimiterOutput output;
    HYD_BOOL reengaged = false;
    int selectedBelowReached = 0;
    int released = -1;
    int step;

    init_brake_input(&input);
    HYD_OutputLimiter_ResetState(&state);
    input.actualPressure = 140.0f;
    for (step = 0; step < 50; ++step) {
        HYD_OutputLimiter_ExecuteWithProtection(&input, &state, &output);
        input.previousCommandFlow = output.commandFlow;
        if (state.brakeEngaged && state.brakeReference == 140.0f && output.pressureLimitActive) {
            break;
        }
    }
    assert(state.brakeEngaged && state.brakeReference == 140.0f);
    assert(output.pressureLimitActive && output.pressureLimitReached);

    input.actualPressure = 130.0f;
    input.drivenVelocity = 60.0f;
    for (step = 0; step < 30; ++step) {
        HYD_OutputLimiter_ExecuteWithProtection(&input, &state, &output);
        input.previousCommandFlow = output.commandFlow;
        if (!output.pressureLimitActive) {
            assert(!state.brakeEngaged);
            assert(!output.pressureLimitReached);
            assert(output.commandFlow == 50.0f);
            released = step;
            break;
        }
        assert(output.pressureLimitReached);
    }
    assert(released >= 0);

    /* 负载重新出现：螺杆回到 30 mm/s，P 以 0.2 bar/拍从 130 爬升，进入制动区第二次交接 */
    input.drivenVelocity = 30.0f;
    for (step = 1; step <= 200; ++step) {
        input.actualPressure = 130.0f + 0.2f * (HYD_REAL)step;
        HYD_OutputLimiter_ExecuteWithProtection(&input, &state, &output);
        input.previousCommandFlow = output.commandFlow;
        if (state.brakeEngaged) {
            reengaged = true;
        }
        if (input.actualPressure >= 138.0f) {
            break;
        }
        assert(!output.pressureLimitReached);
        if (reengaged && output.pressureLimitActive) {
            selectedBelowReached++;
        }
    }
    assert(reengaged);
    assert(selectedBelowReached > 0);
    assert(input.actualPressure >= 138.0f);
    assert(state.brakeEngaged && output.pressureLimitActive && output.pressureLimitReached);
    printf("test_brake_rearm_when_load_releases PASSED (released after %d scans, "
           "%d selected scans below Plim - 2 on re-engagement)\n",
           released + 1, selectedBelowReached);
}

/* 9. 对外限压标志（§4.4 第 7 条）：被选中且交接后 P 曾到 Plim − 2 bar，锁存 */
static void test_brake_reached_flag_latches_at_limit_minus_2(void) {
    HYD_OutputLimiterInput input;
    HYD_OutputLimiterState state;
    HYD_OutputLimiterOutput output;

    init_brake_input(&input);
    input.previousCommandFlow = 40.0f;
    (void)brake_ramp_until_handover(&input, &state, &output);
    assert(output.pressureLimitActive && !output.pressureLimitReached);

    input.actualPressure = 130.0f;
    HYD_OutputLimiter_ExecuteWithProtection(&input, &state, &output);
    assert(output.pressureLimitActive && !output.pressureLimitReached);

    input.actualPressure = 138.0f;
    HYD_OutputLimiter_ExecuteWithProtection(&input, &state, &output);
    assert(output.pressureLimitActive && output.pressureLimitReached);

    input.actualPressure = 137.0f;
    HYD_OutputLimiter_ExecuteWithProtection(&input, &state, &output);
    assert(output.pressureLimitActive && output.pressureLimitReached);
    printf("test_brake_reached_flag_latches_at_limit_minus_2 PASSED\n");
}

/* 10. 交接后制动模式失效（margin 置 0）：清制动状态，本拍即现有 PI 从 previousCommandFlow 起算 */
static void test_brake_falls_back_when_disabled_mid_engagement(void) {
    HYD_OutputLimiterInput input;
    HYD_OutputLimiterInput reference;
    HYD_OutputLimiterState state;
    HYD_OutputLimiterState referenceState;
    HYD_OutputLimiterOutput output;
    HYD_OutputLimiterOutput referenceOut;
    HYD_REAL handover;

    init_brake_input(&input);
    input.previousCommandFlow = 40.0f;
    handover = brake_ramp_until_handover(&input, &state, &output);
    assert(state.brakeEngaged && output.pressureLimitActive);

    input.pressureLimitBrakeMarginBar = 0.0f;
    input.actualPressure = handover + 0.2f;
    reference = input;
    HYD_OutputLimiter_ResetState(&referenceState);
    HYD_OutputLimiter_ExecuteWithProtection(&input, &state, &output);
    HYD_OutputLimiter_ExecuteWithProtection(&reference, &referenceState, &referenceOut);

    assert(!state.brakeEngaged);
    assert(!state.brakeReachedLatch);
    assert(output.commandFlow == referenceOut.commandFlow);
    assert(output.pumpSpeed == referenceOut.pumpSpeed);
    assert(output.pressureLimitActive == referenceOut.pressureLimitActive);
    assert(output.pressureLimitReached == output.pressureLimitActive);
    assert(state.pressureLimitIntegral == referenceState.pressureLimitIntegral);
    assert_real_eq(output.commandFlow, 40.0f + 0.3f * (140.0f - input.actualPressure), 1e-4f,
                   "existing PI restarts from previousCommandFlow");
    printf("test_brake_falls_back_when_disabled_mid_engagement PASSED\n");
}

/* 11. Review Focus 1：段内改 Plim → 回到待命，按新 Plim 重新判断制动点；
 *     旧 Plim 下置位的锁存随之清零，新 Plim 下 P < Plim − 2 时对外标志为假 */
static void test_brake_plim_change_rearms(void) {
    HYD_OutputLimiterInput input;
    HYD_OutputLimiterState state;
    HYD_OutputLimiterOutput output;
    HYD_REAL handover;
    HYD_BOOL reengaged = false;
    int selectedBelowReached = 0;
    int step;

    init_brake_input(&input);
    handover = brake_ramp_until_handover(&input, &state, &output);
    assert(state.brakeEngaged && state.brakeLimit == 140.0f);

    /* Plim 140 下继续以 0.2 bar/拍爬到 138：压力路径被选中，锁存置位 */
    for (step = 1; step <= 100; ++step) {
        input.actualPressure = handover + 0.2f * (HYD_REAL)step;
        HYD_OutputLimiter_ExecuteWithProtection(&input, &state, &output);
        if (input.actualPressure >= 138.0f) {
            break;
        }
    }
    assert(input.actualPressure >= 138.0f);
    assert(state.brakeEngaged && output.pressureLimitActive && output.pressureLimitReached);

    input.effectiveMaxPressure = 160.0f;
    input.actualPressure = 120.0f;
    HYD_OutputLimiter_ExecuteWithProtection(&input, &state, &output);
    assert(!state.brakeEngaged);
    assert(!output.pressureLimitActive && !output.pressureLimitReached);
    assert(output.commandFlow == 50.0f);

    /* P 以 0.2 bar/拍从 120 爬回新的制动区（Plim 160），第二次交接 */
    input.previousCommandFlow = output.commandFlow;
    for (step = 1; step <= 300; ++step) {
        input.actualPressure = 120.0f + 0.2f * (HYD_REAL)step;
        HYD_OutputLimiter_ExecuteWithProtection(&input, &state, &output);
        input.previousCommandFlow = output.commandFlow;
        if (state.brakeEngaged) {
            reengaged = true;
        }
        if (input.actualPressure >= 158.0f) {
            break;
        }
        assert(!output.pressureLimitReached);
        if (reengaged && output.pressureLimitActive) {
            selectedBelowReached++;
        }
    }
    assert(reengaged && state.brakeLimit == 160.0f);
    assert(selectedBelowReached > 0);
    assert(input.actualPressure >= 158.0f);
    assert(state.brakeEngaged && output.pressureLimitActive && output.pressureLimitReached);
    printf("test_brake_plim_change_rearms PASSED "
           "(%d selected scans below new Plim - 2 on re-engagement)\n", selectedBelowReached);
}

/* 12. Review Focus 4：段开始已高于 Plim → 第一拍交接，v = 0，延迟线全为 min(P, Plim) */
static void test_brake_engages_on_first_scan_inside_zone(void) {
    HYD_OutputLimiterInput input;
    HYD_OutputLimiterState state;
    HYD_OutputLimiterOutput output;
    int index;

    init_brake_input(&input);
    HYD_OutputLimiter_ResetState(&state);
    input.actualPressure = 141.0f;
    HYD_OutputLimiter_ExecuteWithProtection(&input, &state, &output);

    assert(state.brakeEngaged);
    assert(state.brakeRate == 0.0f);
    assert(output.commandFlow <= 50.0f);
    assert(state.brakeReference == 140.0f && state.brakeReferenceRate == 0.0f);
    for (index = 0; index < HYD_PRESSURE_REF_DELAY_SAMPLES; ++index) {
        assert(state.brakeDelay[index] == 140.0f);
    }
    printf("test_brake_engages_on_first_scan_inside_zone PASSED\n");
}

/* 13. 抗饱和冻结（§4.4 第 6 条）：P ≤ Plim（lo = 0）、e < 0 且未截断流量 ≤ 0 时积分不动；
 * 对照：e > 0 时积分照常积分。首拍 P 134.5 交接（v = 0，vs = 0）：
 * 积分预置 0 − 134.5/(3.8·20) = −1.770，r_d = 134.5，base ≈ 2.94 + 1.77 = 4.71。
 * 第二拍 P 139.9：e = −5.4，Q = 4.71 + 5·(−5.4) − 1.77 < 0 → 冻结；
 * 若不冻结，积分 += 2.2·(−5.4)·0.001 = −0.012，仍高于 −base，不被下限截回。 */
static HYD_REAL brake_integral_after_second_scan(HYD_REAL pressure,
                                                 HYD_REAL* before,
                                                 HYD_OutputLimiterOutput* output) {
    HYD_OutputLimiterInput input;
    HYD_OutputLimiterState state;

    init_brake_input(&input);
    input.drivenVelocity = 0.0f;
    input.previousCommandFlow = 0.0f;
    input.pressureLimitKp = 5.0f;
    HYD_OutputLimiter_ResetState(&state);

    input.actualPressure = 134.5f;
    HYD_OutputLimiter_ExecuteWithProtection(&input, &state, output);
    assert(state.brakeEngaged);
    assert_real_eq(state.pressureLimitIntegral, -134.5f / (3.8f * 20.0f), 1e-4f,
                   "integral seeded at handover");
    *before = state.pressureLimitIntegral;

    input.actualPressure = pressure;
    HYD_OutputLimiter_ExecuteWithProtection(&input, &state, output);
    assert(state.brakeEngaged);
    assert(output->pressureLimitActive);
    return state.pressureLimitIntegral;
}

static void test_brake_integral_freezes_at_floor_when_error_negative(void) {
    HYD_OutputLimiterOutput output;
    HYD_REAL before;
    HYD_REAL after;

    /* e < 0、Q ≤ lo = 0：输出触底 0，积分不变 */
    after = brake_integral_after_second_scan(139.9f, &before, &output);
    assert(output.commandFlow == 0.0f);
    assert(after == before);

    /* 对照 e > 0（P 134.0 < r_d 134.5）：积分增加 Ki·e·dt = 2.2·0.5·0.001 */
    after = brake_integral_after_second_scan(134.0f, &before, &output);
    assert(output.commandFlow > 0.0f);
    assert(after > before);
    assert_real_eq(after - before, 2.2f * 0.5f * 0.001f, 1e-5f, "integral steps by Ki*e*dt");
    printf("test_brake_integral_freezes_at_floor_when_error_negative PASSED\n");
}

int main(void) {
    test_derate_halves_flow_and_speed();
    test_no_derate_preserves_outputs();
    test_stop_forces_safe_zero();
    test_invalid_ratio_uses_default_derate();
    test_segment_derate_ratio_overrides_default();
    test_pressure_limit_not_selected_below_limit();
    test_pressure_limit_takes_over_before_limit_when_flow_rises();
    test_pressure_limit_over_limit_reduces_flow_with_integral();
    test_pressure_limit_output_never_negative();
    test_pressure_limit_uses_configured_gains();
    test_pressure_limit_closed_loop_settles_at_limit_and_releases();
    test_pressure_limit_and_soft_limit_take_minimum();
    test_pressure_limit_golden_sequence();
    test_brake_off_matches_golden_sequence();
    test_brake_disabled_when_any_condition_missing();
    test_brake_waits_until_braking_point();
    test_brake_handover_is_bumpless_and_seeds_delay_line();
    test_brake_floor_zero_below_limit_and_relief_above();
    test_brake_integral_limits();
    test_brake_segment_end_guard();
    test_brake_rearm_when_load_releases();
    test_brake_reached_flag_latches_at_limit_minus_2();
    test_brake_falls_back_when_disabled_mid_engagement();
    test_brake_plim_change_rearms();
    test_brake_engages_on_first_scan_inside_zone();
    test_brake_integral_freezes_at_floor_when_error_negative();
    test_soft_limit_extend_deceleration();
    test_soft_limit_does_not_block_retract();
    test_no_protection_when_disabled();
    test_allow_negative_flow_passes_negative_input();
    test_allow_negative_flow_clamps_to_min();
    test_allow_negative_flow_false_clamps_to_zero();

    printf("test_output_limiter passed\n");
    return 0;
}
