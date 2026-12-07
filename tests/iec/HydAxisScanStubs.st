(* Offline stand-ins for the C library. One scan returns the scripted reply.
   Execute counters observe every actual rising edge, including rejected ones. *)
FUNCTION_BLOCK HYD_MoveContinuousAbsolute
VAR_INPUT
    AxisID : SINT;
    Execute : BOOL;
    Position : REAL;
    Velocity : REAL;
    EndVelocity : REAL;
    EndVelocityDirection : SINT;
    Acceleration : REAL;
    Deceleration : REAL;
    Jerk : REAL;
    Direction : SINT;
    AdaptEndVelToAvoidOvershoot : BOOL;
    PressureLimit : REAL;
    PumpFlowPercent : REAL;
END_VAR
VAR_OUTPUT
    InEndVelocity : BOOL;
    PositionReached : BOOL;
    Busy : BOOL;
    CommandAborted : BOOL;
    Error : BOOL;
    ErrorID : WORD;
END_VAR
VAR_EXTERNAL
    moveBusy : BOOL;
    movePos : BOOL;
    moveEnd : BOOL;
    moveAborted : BOOL;
    moveError : BOOL;
    posStarts : UINT;
    actualPosExecute : BOOL;
    actualPumpFlowPercent : REAL;
    actualEndVelocity : REAL;
END_VAR
VAR
    executePrev : BOOL;
END_VAR
IF Execute AND NOT executePrev THEN
    posStarts := posStarts + 1;
END_IF;
executePrev := Execute;
actualPosExecute := Execute;
actualPumpFlowPercent := PumpFlowPercent;
actualEndVelocity := EndVelocity;
Busy := Execute AND moveBusy;
PositionReached := Execute AND movePos;
InEndVelocity := Execute AND moveEnd;
CommandAborted := Execute AND moveAborted;
Error := Execute AND moveError;
ErrorID := SEL(Error, WORD#0, WORD#1);
END_FUNCTION_BLOCK

FUNCTION_BLOCK HYD_MoveVelocity
VAR_INPUT
    AxisID : SINT;
    Execute : BOOL;
    ContinuousUpdate : BOOL;
    Velocity : REAL;
    Acceleration : REAL;
    Deceleration : REAL;
    Jerk : REAL;
    Direction : SINT;
    BufferMode : INT;
    PressureLimit : REAL;
END_VAR
VAR_OUTPUT
    Busy : BOOL;
    InVelocity : BOOL;
    CommandAborted : BOOL;
    Error : BOOL;
    ErrorID : WORD;
END_VAR
VAR_EXTERNAL
    velStarts : UINT;
    actualVelExecute : BOOL;
END_VAR
VAR
    executePrev : BOOL;
END_VAR
IF Execute AND NOT executePrev THEN
    velStarts := velStarts + 1;
END_IF;
executePrev := Execute;
actualVelExecute := Execute;
Busy := Execute;
END_FUNCTION_BLOCK

FUNCTION_BLOCK HYD_PressureHandle
VAR_INPUT
    AxisID : SINT;
    Execute : BOOL;
    ContinuousUpdate : BOOL;
    Pressure : REAL;
    PressureRampRate : REAL;
    Duration : REAL;
    FlowLimitPercent : REAL;
    BufferMode : INT;
END_VAR
VAR_OUTPUT
    Busy : BOOL;
    InPressure : BOOL;
    CommandAborted : BOOL;
    Error : BOOL;
    ErrorID : WORD;
END_VAR
VAR_EXTERNAL
    presStarts : UINT;
    actualPresExecute : BOOL;
END_VAR
VAR
    executePrev : BOOL;
END_VAR
IF Execute AND NOT executePrev THEN
    presStarts := presStarts + 1;
END_IF;
executePrev := Execute;
actualPresExecute := Execute;
Busy := Execute;
END_FUNCTION_BLOCK

FUNCTION_BLOCK HYD_Stop
VAR_INPUT
    AxisID : SINT;
    Execute : BOOL;
    Deceleration : REAL;
END_VAR
VAR_OUTPUT
    Done : BOOL;
    Busy : BOOL;
    Error : BOOL;
    ErrorID : WORD;
END_VAR
VAR_EXTERNAL
    stopBusy : BOOL;
    stopDone : BOOL;
    stopError : BOOL;
END_VAR
Busy := Execute AND stopBusy;
Done := Execute AND stopDone;
Error := Execute AND stopError;
ErrorID := SEL(Error, WORD#0, WORD#2);
END_FUNCTION_BLOCK

FUNCTION_BLOCK HYD_ReadStatus
VAR_INPUT
    AxisID : SINT;
    Enable : BOOL;
END_VAR
VAR_OUTPUT
    Valid : BOOL;
    Error : BOOL;
    ErrorID : WORD;
    State : UINT;
    VelocityReference : REAL;
    FlowReference : REAL;
    PressureReference : REAL;
    PressureLimitActive : BOOL;
END_VAR
VAR_EXTERNAL
    statusValid : BOOL;
    statusError : BOOL;
    statusState : UINT;
    statusVelocityRef : REAL;
END_VAR
Valid := Enable AND statusValid;
Error := Enable AND statusError;
ErrorID := SEL(Error, WORD#0, WORD#3);
State := statusState;
VelocityReference := statusVelocityRef;
END_FUNCTION_BLOCK

FUNCTION_BLOCK HYD_CreateMotion
VAR_INPUT
    Use_Simulation : BOOL;
    Mechanism_Type : SINT;
END_VAR
VAR_OUTPUT
    AxisID : SINT;
    Done : BOOL;
    Error : BOOL;
END_VAR
Done := TRUE;
END_FUNCTION_BLOCK

FUNCTION_BLOCK HYD_Reset
VAR_INPUT
    AxisID : SINT;
    Execute : BOOL;
END_VAR
VAR_OUTPUT
    Done : BOOL;
    Error : BOOL;
    ErrorID : WORD;
END_VAR
Done := Execute;
END_FUNCTION_BLOCK

FUNCTION_BLOCK HYD_ReadSimFeedback
VAR_INPUT
    AxisID : SINT;
    Enable : BOOL;
END_VAR
VAR_OUTPUT
    Valid : BOOL;
    Position : REAL;
    Velocity : REAL;
    Flow : REAL;
    Pressure : REAL;
END_VAR
Valid := Enable;
END_FUNCTION_BLOCK

FUNCTION_BLOCK HYD_WriteParameter
VAR_INPUT
    AxisID : SINT;
    Execute : BOOL;
    ParameterNumber : INT;
    Value : LREAL;
END_VAR
VAR_OUTPUT
    Done : BOOL;
END_VAR
Done := Execute;
END_FUNCTION_BLOCK

FUNCTION_BLOCK HYD_SetAxisFeedback
VAR_INPUT
    AxisID : SINT;
    Enable : BOOL;
    Act_Position : REAL;
    Act_Velocity : REAL;
    Act_Flow : REAL;
    Act_Pressure : REAL;
    Timestamp : REAL;
END_VAR
VAR_OUTPUT
    Done : BOOL;
END_VAR
Done := Enable;
END_FUNCTION_BLOCK

FUNCTION_BLOCK HYD_ConfigureToggleMechanism
VAR_INPUT
    AxisID : SINT;
    Execute : BOOL;
END_VAR
VAR_OUTPUT
    Done : BOOL;
    Error : BOOL;
    ErrorID : WORD;
END_VAR
Done := Execute;
END_FUNCTION_BLOCK

FUNCTION_BLOCK HYD_ReadMaxTemplateVelocity
VAR_INPUT
    AxisID : SINT;
    Enable : BOOL;
    XFrom : REAL;
    XTo : REAL;
    Direction : SINT;
END_VAR
VAR_OUTPUT
    Valid : BOOL;
    Error : BOOL;
    ErrorID : WORD;
    MaxVelocity : REAL;
END_VAR
VAR_EXTERNAL
    fixtureMaxVelocity : REAL;
END_VAR
Valid := Enable;
MaxVelocity := fixtureMaxVelocity;
END_FUNCTION_BLOCK
