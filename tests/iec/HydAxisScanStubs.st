(* Offline stand-ins for the C library. The program scripts physical feedback
   and external command admissions. Local Execute edges update the same axis
   owner when the fixture admits the command. *)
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
    CommandID : UDINT;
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
    axisCommandID : UDINT;
    axisCommandKind : INT;
END_VAR
VAR
    executePrev : BOOL;
END_VAR
IF Execute AND NOT executePrev THEN
    posStarts := posStarts + 1;
    CommandID := UDINT#0;
    IF moveBusy AND NOT moveAborted AND NOT moveError THEN
        CommandID := UDINT#1000 + UINT_TO_UDINT(posStarts);
        axisCommandID := CommandID;
        axisCommandKind := 2;
    END_IF;
ELSIF NOT Execute THEN
    CommandID := UDINT#0;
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
    velBusy : BOOL;
    velAborted : BOOL;
    axisCommandID : UDINT;
    axisCommandKind : INT;
END_VAR
VAR
    executePrev : BOOL;
END_VAR
IF Execute AND NOT executePrev THEN
    velStarts := velStarts + 1;
    axisCommandID := UDINT#3000 + UINT_TO_UDINT(velStarts);
    axisCommandKind := 3;
END_IF;
executePrev := Execute;
actualVelExecute := Execute;
Busy := Execute AND velBusy;
CommandAborted := Execute AND velAborted;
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
    presBusy : BOOL;
    presAborted : BOOL;
    axisCommandID : UDINT;
    axisCommandKind : INT;
END_VAR
VAR
    executePrev : BOOL;
END_VAR
IF Execute AND NOT executePrev THEN
    presStarts := presStarts + 1;
    axisCommandID := UDINT#4000 + UINT_TO_UDINT(presStarts);
    axisCommandKind := 4;
END_IF;
executePrev := Execute;
actualPresExecute := Execute;
Busy := Execute AND presBusy;
CommandAborted := Execute AND presAborted;
END_FUNCTION_BLOCK

FUNCTION_BLOCK HYD_Stop
VAR_INPUT
    AxisID : SINT;
    Execute : BOOL;
    Deceleration : REAL;
    ExpectedCommandID : UDINT;
END_VAR
VAR_OUTPUT
    Done : BOOL;
    Busy : BOOL;
    Error : BOOL;
    ErrorID : WORD;
    CommandAborted : BOOL;
    CommandID : UDINT;
END_VAR
VAR_EXTERNAL
    stopBusy : BOOL;
    stopDone : BOOL;
    stopError : BOOL;
    axisCommandID : UDINT;
    axisCommandKind : INT;
    commandDuringStopScan : UDINT;
    stopAdmissions : UINT;
END_VAR
VAR
    executePrev : BOOL;
END_VAR
IF NOT Execute THEN
    CommandID := UDINT#0;
    CommandAborted := FALSE;
ELSIF NOT executePrev THEN
    (* Mirrors an independent admission visible to the Stop pre-scan after
       the production FB last read axis status. *)
    IF commandDuringStopScan <> UDINT#0 THEN
        axisCommandID := commandDuringStopScan;
        axisCommandKind := 2;
        commandDuringStopScan := UDINT#0;
    END_IF;
    CommandAborted := (ExpectedCommandID <> UDINT#0) AND (ExpectedCommandID <> axisCommandID);
    IF NOT CommandAborted AND stopBusy AND NOT stopError THEN
        stopAdmissions := stopAdmissions + 1;
        CommandID := UDINT#2000 + UINT_TO_UDINT(stopAdmissions);
        axisCommandID := CommandID;
        axisCommandKind := 5;
    END_IF;
ELSIF (CommandID <> UDINT#0) AND (CommandID <> axisCommandID) THEN
    CommandAborted := TRUE;
END_IF;
executePrev := Execute;
Error := Execute AND stopError AND NOT CommandAborted;
Busy := Execute AND stopBusy AND NOT CommandAborted AND NOT Error;
Done := Execute AND stopDone AND NOT CommandAborted AND NOT Error;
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
    CommandID : UDINT;
    CommandKind : INT;
END_VAR
VAR_EXTERNAL
    statusValid : BOOL;
    statusError : BOOL;
    statusState : UINT;
    statusVelocityRef : REAL;
    axisCommandID : UDINT;
    axisCommandKind : INT;
END_VAR
Valid := Enable AND statusValid;
Error := Enable AND statusError;
ErrorID := SEL(Error, WORD#0, WORD#3);
State := statusState;
VelocityReference := statusVelocityRef;
CommandID := axisCommandID;
CommandKind := axisCommandKind;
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
