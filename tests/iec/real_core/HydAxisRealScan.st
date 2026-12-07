PROGRAM HydAxisRealScan
VAR
    AxisReference : ST_HydAxisRef;
    Axis : FB_HydAxis;
    StartCommand : BOOL;
    StopCommand : BOOL;
    PositionCommand : UDINT;
    EndSpeedCommand : UINT;
    ExternalMoveCommand : BOOL;
    ExternalStopCommand : BOOL;
    ExternalMove : HYD_MoveContinuousAbsolute;
    ExternalStop : HYD_Stop;
    ExternalStatus : HYD_ReadStatus;
END_VAR

IF AxisReference.iAxisID >= 0 THEN
    ExternalMove(AXISID := AxisReference.iAxisID, EXECUTE := ExternalMoveCommand,
        POSITION := 160.0, VELOCITY := 70.0, ENDVELOCITY := 0.0,
        DIRECTION := 1, ENDVELOCITYDIRECTION := 1, ACCELERATION := 100.0, DECELERATION := 150.0);
    ExternalStop(AXISID := AxisReference.iAxisID, EXECUTE := ExternalStopCommand,
        DECELERATION := 75.0);
    ExternalStatus(AXISID := AxisReference.iAxisID, ENABLE := TRUE);
END_IF;

Axis(stHydAxisRef := AxisReference, bStart := StartCommand, bStop := StopCommand,
    uiDir := 1, uiMode := 1, uiPres := 0, uiSpd := 500, uiEndSpd := EndSpeedCommand,
    udiPos := PositionCommand, uiAcc := 100, uiDec := 150);
END_PROGRAM
