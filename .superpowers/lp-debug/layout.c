#include <stdio.h>
#include <stddef.h>
#include "motion_control.h"
int main(void) {
    printf("FB %zu params %zu pcstate %zu\n", sizeof(HYD_MotionControlFB), sizeof(HYD_MotionFBParams),
           sizeof(HYD_PressureControllerState));
    printf("off _lastCommandedFlow %zu _lastFeedbackTimestamp %zu _simTick %zu _pressureController %zu _params %zu\n",
           offsetof(HYD_MotionControlFB, _lastCommandedFlow), offsetof(HYD_MotionControlFB, _lastFeedbackTimestamp),
           offsetof(HYD_MotionControlFB, _simTick), offsetof(HYD_MotionControlFB, _pressureController),
           offsetof(HYD_MotionControlFB, _params));
    printf("pc: pushRate %zu notch %zu rbfPid %zu referenceDelay %zu\n", offsetof(HYD_PressureControllerState, pushRate),
           offsetof(HYD_PressureControllerState, notch), offsetof(HYD_PressureControllerState, rbfPid),
           offsetof(HYD_PressureControllerState, referenceDelay));
    return 0;
}
