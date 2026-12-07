EDITS = [
("""    HYD_PressureRippleCompOutput rippleOutput;
    HYD_REAL notchedPressure;

    if (output == NULL) return;
""", """    HYD_PressureRippleCompOutput rippleOutput;
    HYD_REAL notchedPressure;
    HYD_REAL motionFlow = 0.0;

    if (output == NULL) return;
"""),
("""    if (HYD_ExecuteZeroTargetDump(segment, state, input, output)) return;
""", """    if (HYD_ExecuteZeroTargetDump(segment, state, input, output)) {
        state->motionShare = 0.0f;
        return;
    }
"""),
("""    trackedOutputFlow = HYD_ClampReal(state->previousOutput, config.outputMin, config.outputMax);

    output->appliedStrategy = config.strategy;
""", """    trackedOutputFlow = HYD_ClampReal(state->previousOutput, config.outputMin, config.outputMax);

    if (modelActive) {
        motionFlow = HYD_ResolveMotionFeed(segment, state, input, feedforwardFlow,
                                           config.outputMax, trackingRequested,
                                           trackedOutputFlow, config.dt);
        feedforwardFlow += motionFlow;
    } else {
        state->motionShare = 0.0f;
    }

    output->appliedStrategy = config.strategy;
"""),
("""    output->feedforwardFlow = feedforwardFlow;
    output->requestedOutputMin""", """    output->feedforwardFlow = feedforwardFlow;
    output->motionFeedFlow = motionFlow;
    output->requestedOutputMin"""),
("""        HYD_WriteModelDebug(input, feedforwardFlow, output->feedbackFlow, 0.0f,
                            &rippleOutput, error, HYD_TRUE);
""", """        HYD_WriteModelDebug(input, feedforwardFlow, output->feedbackFlow, 0.0f,
                            &rippleOutput, error, HYD_TRUE, motionFlow);
"""),
("""        HYD_WriteModelDebug(input, feedforwardFlow, output->feedbackFlow, rippleFlow,
                            &rippleOutput, error, HYD_FALSE);
""", """        HYD_WriteModelDebug(input, feedforwardFlow, output->feedbackFlow, rippleFlow,
                            &rippleOutput, error, HYD_FALSE, motionFlow);
"""),
]
