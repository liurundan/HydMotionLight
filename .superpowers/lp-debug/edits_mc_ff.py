EDITS = [("""        pressureInput.measuredPressure = fb->AXIS_REF.pressure;
        /* Feedforward is a nominal holding flow, but it must not bypass the
         * active process/pump cap when a low percentage is selected. */
        pressureInput.feedforwardFlow = HYD_ClampReal(
            segment->targetFlow, 0.0f, pressureInput.outputMax) / 3.5f;
        /* The pressure controller owns the reverse-flow policy.  Expose the
         * complete configured pump capability; the controller will set this
         * to zero when reverse relief is not currently allowed. */
        pressureInput.outputMin = HYD_GetPressureReliefFlow(fb);
        HYD_MotionControlFB_GetEffectivePumpConfig(fb, &pressureInput.flowToPumpSpeedGain,
                                                   &pressureInput.pumpSpeedLimit);
""", """        pressureInput.measuredPressure = fb->AXIS_REF.pressure;
        /* The pressure controller owns the reverse-flow policy.  Expose the
         * complete configured pump capability; the controller will set this
         * to zero when reverse relief is not currently allowed. */
        pressureInput.outputMin = HYD_GetPressureReliefFlow(fb);
        HYD_MotionControlFB_GetEffectivePumpConfig(fb, &pressureInput.flowToPumpSpeedGain,
                                                   &pressureInput.pumpSpeedLimit);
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
""")]
