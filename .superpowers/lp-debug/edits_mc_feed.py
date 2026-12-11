EDITS = [
# Rate estimate helper, placed before HYD_GetControlTimestamp.
("""static HYD_TIME HYD_GetControlTimestamp(const HYD_MotionControlFB* fb) {
""", """/* Filtered position rate for the motion flow feed (parameter 45), updated on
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

static HYD_TIME HYD_GetControlTimestamp(const HYD_MotionControlFB* fb) {
"""),
# Prime: re-anchor the position; a fresh start (no flow carryover) forgets the old rate.
("""    fb->_lastFeedbackTimestamp = controllerTime;
    fb->_simLastFeedbackTick = fb->_simTick;
    HYD_RampController_Init(&fb->_rampController, fb->AXIS_REF.pressure, controllerTime);
""", """    fb->_lastFeedbackTimestamp = controllerTime;
    fb->_simLastFeedbackTick = fb->_simTick;
    fb->_motionPrevPosition = fb->AXIS_REF.position;
    if (!allowFlowCarryover) {
        fb->_motionRate = 0.0f;
    }
    HYD_RampController_Init(&fb->_rampController, fb->AXIS_REF.pressure, controllerTime);
"""),
# Hold entry: resuming starts the rate from zero.
("""    fb->_holdStateTime = timestamp;
    fb->_simHoldStartTick = fb->_simTick;
    fb->_lastFeedbackTimestamp = HYD_GetControlTimestamp(fb);
""", """    fb->_holdStateTime = timestamp;
    fb->_simHoldStartTick = fb->_simTick;
    fb->_motionRate = 0.0f;
    fb->_lastFeedbackTimestamp = HYD_GetControlTimestamp(fb);
"""),
# Running scan: update the rate.
("""    deltaTime = HYD_GetRunningDeltaTime(fb);

    {
        HYD_REAL effectiveGain, effectiveLimit;
""", """    deltaTime = HYD_GetRunningDeltaTime(fb);
    HYD_UpdateMotionRate(fb, deltaTime);

    {
        HYD_REAL effectiveGain, effectiveLimit;
"""),
# Pressure input: motion feed fields.
("""        pressureInput.rippleComp = &fb->_pressureRippleComp;
        pressureInput.timestamp = HYD_GetCurrentSegmentTime(fb);
""", """        pressureInput.rippleComp = &fb->_pressureRippleComp;
        /* Parameter 44 is also the low/high-pressure boundary of the motion feed. */
        pressureInput.motionFeedMaxTarget = fb->_params.pressurePushMinBar;
        pressureInput.motionFeedMinVelocity = fb->_params.pressureMotionMinVel;
        pressureInput.drivenVelocity = HYD_GetDrivenVelocity(fb);
        pressureInput.timestamp = HYD_GetCurrentSegmentTime(fb);
"""),
# Param defaults, read, write.
("""    fb->_params.pressurePushMinBar = 0.0f;
""", """    fb->_params.pressurePushMinBar = 0.0f;
    fb->_params.pressureMotionMinVel = 0.0f;
"""),
("""        case HYD_PARAM_PRESSURE_PUSH_MIN_BAR:          *value = fb->_params.pressurePushMinBar; break;
""", """        case HYD_PARAM_PRESSURE_PUSH_MIN_BAR:          *value = fb->_params.pressurePushMinBar; break;
        case HYD_PARAM_PRESSURE_MOTION_MIN_VEL:        *value = fb->_params.pressureMotionMinVel; break;
"""),
("""        case HYD_PARAM_PRESSURE_PUSH_MIN_BAR:
            if (!isfinite(value) || value < 0.0f) return false;
            fb->_params.pressurePushMinBar = value;
            break;
""", """        case HYD_PARAM_PRESSURE_PUSH_MIN_BAR:
            if (!isfinite(value) || value < 0.0f) return false;
            fb->_params.pressurePushMinBar = value;
            break;
        case HYD_PARAM_PRESSURE_MOTION_MIN_VEL:
            if (!isfinite(value) || value < 0.0f) return false;
            fb->_params.pressureMotionMinVel = value;
            break;
"""),
]
