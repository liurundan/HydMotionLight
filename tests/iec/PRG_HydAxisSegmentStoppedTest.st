(* Each scenario starts with a fresh program instance. One program invocation
   is one 1 ms task tick and calls the production FB exactly once. The inputs
   below are scripted adapter replies, with velocity thresholds separately
   exercised by the real C integration tests.

    1 approach Stop                     2 Stop in end-velocity phase
    3 continuous nonzero handover        4 natural completion, position restart
    5 natural completion, velocity       6 natural completion, pressure
    7 same-mode Start + Stop             8 different-mode Start + Stop
    9 Stop at entry to 105              10 Stop after the Execute low scan
   11 idle Start + Stop                 12 immediate Stop.Done, delayed Move receipt
   13 Stop takes over zero-end Move     14 velocity Stop
   15 pressure Stop                     16 immediate Done with axis fault
   17 residual velocity timeout         18 EStop + Stop, alarm reset
   19 Move aborted before Stop          20 low-scan immediate Done for the original Move
   21 Start during Stop and Done exit   22 invalid status during Stop confirmation
   23 immediate Done without evidence   24 independent command preemption
   25 Move error with completion bits   26 first idle Stop
   27 Move completes on Stop scan       28 rejected restart after natural completion
   29 fresh velocity Start on reissue   30 fresh same-mode Start on reissue
   31 toggle speed scaling captured on the accepted external Start
   32 stale Move receipt and RUNNING    33 emergency on Stop.Done consumption
   34 fresh FAULT on Stop exit          35 repeated Stop after natural completion
   36 terminal Move evidence gates in a valid FINISHED state
   37 unrelated Move finishes in gap    38 an independent Move steals Busy Stop
   39 an independent Stop finishes between two Busy Stop polls
   40 unrelated FINISHED after natural  41 unrelated FINISHED before Stop.Done consumption
   42 new Move during Stop pre-scan     43 repeat Stop after owned Busy/Done
   44 external Move preempts pending EStop
   45 velocity Stop after external preemption
   46 velocity Done without a FINISHED status
   47 later Stop clears the service result
*)
PROGRAM PRG_HydAxisSegmentStoppedTest
VAR_EXTERNAL
    testScenario : INT;
    testScan : INT;
    testFailure : INT;
    testFinished : BOOL;
    posStarts : UINT;
    velStarts : UINT;
    presStarts : UINT;
    actualPosExecute : BOOL;
    actualVelExecute : BOOL;
    actualPresExecute : BOOL;
    actualPumpFlowPercent : REAL;
    actualEndVelocity : REAL;
    fixtureMaxVelocity : REAL;
    moveBusy : BOOL;
    movePos : BOOL;
    moveEnd : BOOL;
    moveAborted : BOOL;
    moveError : BOOL;
    velBusy : BOOL;
    velAborted : BOOL;
    presBusy : BOOL;
    presAborted : BOOL;
    stopBusy : BOOL;
    stopDone : BOOL;
    stopError : BOOL;
    statusValid : BOOL;
    statusError : BOOL;
    statusState : UINT;
    statusVelocityRef : REAL;
    axisCommandID : UDINT;
    axisCommandKind : INT;
    commandDuringStopScan : UDINT;
END_VAR
VAR
    dut : FB_HydAxis;
    axisRef : ST_HydAxisRef;
    phase, nextPhase, stepBefore, expectedStep : INT;
    expectedPosStarts, expectedVelStarts, expectedPresStarts : UINT;
    startPulse, stopPulse, emergencyPulse, resetPulse : BOOL;
    mode : UINT := 1;
    flowPercentMode : BOOL;
    endSpeed : UINT := 100;
    expectedStopped, stopOwnsPosition : BOOL;
    checkReached, checkAlarm : BOOL;
    checkMoveLevel, expectedMoveLevel : BOOL;
    checkStopPins, expectedStopAborted, expectedStopBusy, expectedStopDone : BOOL;
    checkEmergencyStopPins, checkEmergencyAlarm : BOOL;
    expectedStopGuard, expectedStopID : UDINT;
    checkStatusTicket : BOOL;
    expectedStatusID : UDINT;
    expectedStatusKind : INT;
    checkIdleOutputs : BOOL;
END_VAR

IF testFinished OR (testFailure <> 0) THEN RETURN; END_IF;
testScan := testScan + 1;
stepBefore := axisRef.iStep;
nextPhase := phase + 1;
startPulse := FALSE;
stopPulse := FALSE;
emergencyPulse := FALSE;
resetPulse := FALSE;
moveBusy := TRUE;
movePos := FALSE;
moveEnd := FALSE;
moveAborted := FALSE;
moveError := FALSE;
velBusy := TRUE;
velAborted := FALSE;
presBusy := TRUE;
presAborted := FALSE;
stopBusy := FALSE;
stopDone := FALSE;
stopError := FALSE;
statusValid := TRUE;
statusError := FALSE;
statusState := 2; (* HYD_STATUS_RUNNING *)
statusVelocityRef := 10.0;
axisRef.rActVelocity := 10.0;
fixtureMaxVelocity := 100.0;
expectedStopped := FALSE;
expectedStep := 100;
checkReached := FALSE;
checkAlarm := FALSE;
checkMoveLevel := FALSE;
expectedMoveLevel := FALSE;
checkStopPins := FALSE;
checkEmergencyStopPins := FALSE;
checkEmergencyAlarm := FALSE;
expectedStopGuard := UDINT#0;
expectedStopID := UDINT#0;
expectedStopAborted := FALSE;
expectedStopBusy := FALSE;
expectedStopDone := FALSE;
checkStatusTicket := FALSE;
expectedStatusID := UDINT#0;
expectedStatusKind := 0;
checkIdleOutputs := FALSE;

CASE phase OF
    0: (* initialization, with all edge inputs low *)
        IF (testScenario < 1) OR (testScenario > 47) THEN testFailure := 1; END_IF;
        axisRef.rMaxSpeed := 100.0;
        axisRef.rCylinderExtendArea := 1000.0;
        axisRef.rCylinderRetractArea := 1000.0;
        axisRef.rZeroEndSettleVelocity := 3.0;
        statusState := 0;
        expectedStep := 10;
        nextPhase := 10;
        IF testScenario = 31 THEN
            axisRef.iMechanismType := 1;
            expectedStep := 1;
            nextPhase := 1;
        END_IF;

    1: (* Configure the toggle mechanism for the scale-capture scenario. *)
        statusState := 0;
        expectedStep := 10;
        nextPhase := 10;

    10: (* first command *)
        IF (testScenario = 11) OR (testScenario = 26) THEN
            startPulse := testScenario = 11;
            stopPulse := TRUE;
            stopDone := TRUE;
            statusState := 0;
            expectedStep := 200;
            nextPhase := 55;
            checkStopPins := TRUE;
            expectedStopDone := TRUE;
        ELSE
            startPulse := TRUE;
            CASE testScenario OF
                4,5,6,12,13,16,18,19,20,24,25,27,28,32,35,36,37,40,42: endSpeed := 0;
                14,45,46,47: mode := 2;
                15: mode := 3;
            END_CASE;
            CASE mode OF
                1: expectedPosStarts := 1;
                2: expectedVelStarts := 1;
                3: expectedPresStarts := 1;
            END_CASE;
        END_IF;

    11: (* old segment remains busy. Preload the next request without a start. *)
        CASE testScenario OF
            1,7,8,13,14,15,17,19,21,22,33,34,38,39,41,43,45,46,47: nextPhase := 30;
            2,3:
                axisRef.rActPosition := 100.0;
                endSpeed := 0;
                movePos := TRUE;
                moveEnd := TRUE;
                checkReached := TRUE;
                IF testScenario = 2 THEN nextPhase := 30; ELSE nextPhase := 40; END_IF;
            4,5,6,18,28,35,40:
                endSpeed := 100;
                nextPhase := 20;
            9,10,20,29,30,31,37,42: nextPhase := 40;
            12,16,23,27: nextPhase := 50;
            24: nextPhase := 70;
            25: nextPhase := 75;
            32: nextPhase := 91;
            36: nextPhase := 100;
            44: nextPhase := 108;
        END_CASE;

    20: (* Actual velocity meets parameter 36, reference does not. *)
        movePos := TRUE;
        moveEnd := TRUE;
        checkReached := TRUE;
        axisRef.rActPosition := 100.0;
        axisRef.rActVelocity := 1.5;
        statusVelocityRef := 4.5;

    21,22,23,24,25:
        (* Core returns the accepted command's completion record. Hold it for
           three reads, mask one invalid status sample, then recover. *)
        moveBusy := FALSE;
        movePos := TRUE;
        moveEnd := TRUE;
        statusState := 6;
        axisRef.rActVelocity := 1.5;
        statusVelocityRef := 0.0;
        statusValid := phase <> 24;
        expectedStopped := statusValid;
        IF testScenario = 40 THEN nextPhase := 106; END_IF;
        IF phase = 25 THEN
            CASE testScenario OF
                4,28: nextPhase := 40;
                5,6: nextPhase := 26;
                18: nextPhase := 80;
                35: nextPhase := 95;
            END_CASE;
        END_IF;

    26: (* Accepting another type of movement clears the old result. *)
        startPulse := TRUE;
        IF testScenario = 5 THEN
            mode := 2;
            expectedVelStarts := expectedVelStarts + 1;
        ELSE
            mode := 3;
            expectedPresStarts := expectedPresStarts + 1;
        END_IF;
        nextPhase := 37;

    30: (* Stop rising edge. A command aborted before this Stop cannot be owned. *)
        stopPulse := TRUE;
        stopBusy := TRUE;
        startPulse := (testScenario = 7) OR (testScenario = 8);
        IF testScenario = 8 THEN mode := 2; END_IF;
        expectedStep := 200;
        (* Can this Stop still steady the segment this instance started?
           Position, velocity and pressure segments all count; 19 lost its
           Move before the edge and 45 was preempted by another command. *)
        stopOwnsPosition := (testScenario <> 19) AND (testScenario <> 45);
        checkStopPins := TRUE;
        expectedStopBusy := TRUE;
        expectedStopID := UDINT#2001;
        (* Only position segments carry a command guard; service segments
           keep the whole-axis Stop. *)
        IF (testScenario <> 14) AND (testScenario <> 15) AND (testScenario < 45) THEN
            expectedStopGuard := UDINT#1001;
        END_IF;
        IF testScenario = 45 THEN
            (* Another command already owns the axis when this Stop rises. *)
            velBusy := FALSE;
            velAborted := TRUE;
            axisCommandID := UDINT#9001;
            axisCommandKind := 3;
        END_IF;
        IF testScenario = 19 THEN
            (* Move already reports preemption before Stop's rising edge. *)
            axisCommandID := UDINT#9001;
            axisCommandKind := 2;
            moveBusy := FALSE;
            moveAborted := TRUE;
            expectedStopAborted := TRUE;
            expectedStopBusy := FALSE;
            expectedStopID := UDINT#0;
            nextPhase := 104;
        END_IF;

    31: (* Takeover receipt one scan later, before Stop.Done. Residual speed
           1.5 mm/s still blocks Stop with a zero velocity reference. *)
        startPulse := testScenario = 21;
        moveBusy := FALSE;
        moveAborted := TRUE;
        stopBusy := TRUE;
        axisRef.rActVelocity := 1.5;
        statusVelocityRef := 0.0;
        expectedStep := 200;
        IF testScenario = 17 THEN nextPhase := 60; END_IF;

    32: (* Completion arrives after the CASE, on a scan still in 200. *)
        moveBusy := FALSE;
        moveAborted := TRUE;
        stopDone := TRUE;
        axisRef.rActVelocity := 0.005;
        statusVelocityRef := 0.0;
        statusState := 6;
        IF testScenario = 46 THEN
            (* The scan that will consume this Done is not FINISHED. *)
            statusState := 2;
        END_IF;
        statusValid := testScenario <> 22;
        expectedStep := 200;
        IF testScenario = 22 THEN nextPhase := 45; END_IF;
        IF (testScenario = 38) OR (testScenario = 39) THEN
            (* The old Stop was Busy at the preceding poll. A new owner
               arrives before this poll and can even finish in that gap. *)
            axisCommandID := UDINT#9001;
            axisCommandKind := 2;
            IF testScenario = 38 THEN
                statusState := 2;
                stopDone := FALSE;
                stopBusy := TRUE;
            ELSE
                axisCommandKind := 5;
            END_IF;
            checkStopPins := TRUE;
            expectedStopGuard := UDINT#1001;
            expectedStopID := UDINT#2001;
            expectedStopAborted := TRUE;
            checkStatusTicket := TRUE;
            expectedStatusID := UDINT#9001;
            expectedStatusKind := axisCommandKind;
            nextPhase := 104;
        END_IF;

    33: (* Consume Done and ignore a coincident Start. *)
        checkMoveLevel := TRUE;
        startPulse := testScenario = 21;
        statusState := 6;
        expectedStep := 10;
        expectedStopped := stopOwnsPosition;
        CASE testScenario OF
            33: (* Emergency takes precedence while consuming normal Stop.Done. *)
                emergencyPulse := TRUE;
                checkMoveLevel := FALSE;
                stopDone := TRUE;
                expectedStopped := FALSE;
                expectedStep := 300;
                nextPhase := 81;
            34: (* ReadStatus now faults after CASE saw the earlier FINISHED. *)
                statusState := 7;
                expectedStopped := FALSE;
                expectedStep := 900;
                nextPhase := 97;
            46: (* Done consumed without a FINISHED axis status. *)
                expectedStopped := FALSE;
            41: (* CASE consumes the old Done; ReadStatus sees another
                   finished Stop since the preceding poll. *)
                axisCommandID := UDINT#9001;
                axisCommandKind := 5;
                checkStatusTicket := TRUE;
                expectedStatusID := UDINT#9001;
                expectedStatusKind := 5;
                expectedStopped := FALSE;
                checkIdleOutputs := TRUE;
                nextPhase := 105;
        END_CASE;

    34,35: (* No cancelled or prematurely issued start may be replayed. *)
        startPulse := (phase = 34) AND (testScenario = 21);
        statusState := 6;
        expectedStep := 10;
        expectedStopped := stopOwnsPosition;
        IF (testScenario = 46) OR (testScenario = 47) THEN expectedStopped := FALSE; END_IF;
        IF testScenario = 43 THEN nextPhase := 95; END_IF;
        IF testScenario = 47 THEN
            IF phase = 34 THEN
                (* Another Stop completes on the axis and takes the ticket. *)
                axisCommandID := UDINT#9001;
                axisCommandKind := 5;
            ELSE
                nextPhase := 999;
            END_IF;
        END_IF;

        IF (testScenario = 11) OR (testScenario = 26) THEN
            statusState := 0;
            expectedStopped := TRUE;
            IF testScenario = 26 THEN nextPhase := 111; ELSE nextPhase := 113; END_IF;
        END_IF;

    36: (* A new external edge is now eligible. Count at the actual adapter. *)
        mode := 1;
        startPulse := TRUE;
        expectedPosStarts := expectedPosStarts + 1;

    37,38: (* No second edge follows the accepted restart. *)
        IF phase = 38 THEN
            IF testScenario = 4 THEN nextPhase := 90; ELSE nextPhase := 999; END_IF;
        END_IF;

    40: (* Same-mode request, old Execute is still high. *)
        startPulse := TRUE;
        checkMoveLevel := TRUE;
        expectedMoveLevel := TRUE;
        expectedStep := 105;
        IF testScenario = 31 THEN
            flowPercentMode := TRUE;
            fixtureMaxVelocity := 160.0;
        END_IF;
        IF (testScenario = 4) OR (testScenario = 28) THEN
            statusState := 6; movePos := TRUE; moveEnd := TRUE; moveBusy := FALSE;
        END_IF;

    41: (* Execute low scan, unless Stop won before it. *)
        checkMoveLevel := TRUE;
        expectedMoveLevel := testScenario = 9;
        IF testScenario = 31 THEN
            flowPercentMode := FALSE;
            fixtureMaxVelocity := 80.0;
        END_IF;
        IF testScenario = 4 THEN statusState := 6; END_IF;
        IF testScenario = 37 THEN
            (* The independent position command finishes while Execute is
               low, before the normal Stop edge. Kind alone cannot qualify it. *)
            axisCommandID := UDINT#9001;
            axisCommandKind := 2;
            statusState := 6;
        END_IF;
        IF testScenario = 9 THEN
            stopPulse := TRUE;
            stopBusy := TRUE;
            expectedStep := 200;
            stopOwnsPosition := TRUE;
            nextPhase := 31;
            checkStopPins := TRUE;
            expectedStopGuard := UDINT#1001;
            expectedStopID := UDINT#2001;
            expectedStopBusy := TRUE;
        END_IF;

    42: (* The scan where a new Move Execute would rise. *)
        checkMoveLevel := TRUE;
        expectedMoveLevel := (testScenario <> 10) AND (testScenario <> 20)
            AND (testScenario <> 37) AND (testScenario <> 42);
        (* On the actual restart edge the drive receives zero end velocity;
           the value on the earlier external Start scan was nonzero. *)
        IF testScenario = 4 THEN endSpeed := 0; END_IF;
        IF testScenario = 31 THEN fixtureMaxVelocity := 40.0; END_IF;
        CASE testScenario OF
            10,20,37,42:
                stopPulse := TRUE;
                expectedStep := 200;
                checkStopPins := TRUE;
                expectedStopGuard := UDINT#1001;
                checkStatusTicket := TRUE;
                IF testScenario = 10 THEN
                    stopBusy := TRUE;
                    stopOwnsPosition := TRUE;
                    nextPhase := 31;
                    expectedStopID := UDINT#2001;
                    expectedStopBusy := TRUE;
                    expectedStatusID := UDINT#2001;
                    expectedStatusKind := 5;
                ELSIF testScenario = 20 THEN
                    stopDone := TRUE;
                    statusState := 6;
                    stopOwnsPosition := TRUE;
                    nextPhase := 33;
                    expectedStopDone := TRUE;
                    expectedStatusID := UDINT#1001;
                    expectedStatusKind := 2;
                ELSE
                    expectedStopAborted := TRUE;
                    expectedStatusID := UDINT#9001;
                    expectedStatusKind := 2;
                    nextPhase := 104;
                    IF testScenario = 37 THEN
                        stopDone := TRUE;
                        statusState := 6;
                    ELSE
                        (* ReadStatus still held the original owner when the
                           Stop request began. The pre-scan admits a new
                           running Move before the guard is evaluated. *)
                        commandDuringStopScan := UDINT#9001;
                        stopBusy := TRUE;
                    END_IF;
                END_IF;
            29: (* The fresh cross-mode edge wins over the pending position reissue. *)
                startPulse := TRUE;
                mode := 2;
                checkMoveLevel := FALSE;
                expectedVelStarts := expectedVelStarts + 1;
                nextPhase := 37;
            30: (* Reissue the position command and accept the next external Start. *)
                startPulse := TRUE;
                expectedStep := 105;
                expectedPosStarts := expectedPosStarts + 1;
                nextPhase := 43;
            28: (* Adapter rejects the new request. *)
                moveBusy := FALSE; moveError := TRUE;
                expectedPosStarts := expectedPosStarts + 1;
                nextPhase := 76;
        ELSE
            expectedPosStarts := expectedPosStarts + 1;
            nextPhase := 37;
        END_CASE;

    43: (* Low scan for the additional same-mode edge. *)
        checkMoveLevel := TRUE;
    44:
        checkMoveLevel := TRUE;
        expectedMoveLevel := TRUE;
        expectedPosStarts := expectedPosStarts + 1;
        nextPhase := 37;

    45: (* Stop.Done persists while status is unavailable. *)
        stopDone := TRUE;
        statusValid := FALSE;
        statusState := 6;
        expectedStep := 200;

    46: (* Production CASE reads the preceding sample, then ReadStatus refreshes. *)
        stopDone := TRUE;
        statusState := 6;
        expectedStep := 200;
        nextPhase := 33;

    50: (* Stop's internal pre-scan completes immediately. *)
        stopPulse := TRUE;
        stopDone := TRUE;
        statusState := 6;
        expectedStep := 200;
        CASE testScenario OF
            12: nextPhase := 51;
            16: statusState := 7; nextPhase := 54;
            23: stopOwnsPosition := FALSE; nextPhase := 33;
            27:
                moveBusy := FALSE; movePos := TRUE; moveEnd := TRUE;
                stopOwnsPosition := TRUE; nextPhase := 33;
        END_CASE;

    51: (* The preceding Move call had not yet seen its completion receipt.
           Refresh with Execute still high and without a second rising edge. *)
        checkMoveLevel := TRUE;
        expectedMoveLevel := TRUE;
        stopDone := TRUE;
        moveBusy := FALSE;
        movePos := TRUE;
        moveEnd := TRUE;
        statusState := 6;
        expectedStep := 200;
        stopOwnsPosition := TRUE;
        nextPhase := 33;

    54: (* Consume the first Done while the core remains faulted. *)
        statusState := 7;
        expectedStep := -1;
        nextPhase := 56;

    56: (* Later FINISHED from another source cannot qualify the faulted Stop. *)
        statusState := 6;
        expectedStep := -1;
        nextPhase := 999;

    55: (* Idle Stop publishes its acknowledgement on returning to Ready. *)
        statusState := 0;
        expectedStep := 10;
        expectedStopped := TRUE;
        nextPhase := 35;

    60: (* A distinct physical branch: persistent residual speed trips watchdog. *)
        axisRef.rActVelocity := 1.5;
        statusVelocityRef := 0.0;
        moveBusy := FALSE;
        moveAborted := TRUE;
        stopError := TRUE;
        statusState := 7;
        expectedStep := 200;
        nextPhase := 61;

    61,76:
        statusState := 7;
        expectedStep := 900;
        checkAlarm := TRUE;
        nextPhase := 82;

    70: (* A separate command source aborts this Move. *)
        axisCommandID := UDINT#9001;
        axisCommandKind := 2;
        moveBusy := FALSE;
        moveAborted := TRUE;
    71:
        (* An unrelated FINISHED must not revive the old position ownership. *)
        statusState := 6;
        moveBusy := FALSE;
        movePos := TRUE;
        moveEnd := TRUE;
        nextPhase := 999;

    75:
        moveBusy := FALSE;
        movePos := TRUE;
        moveEnd := TRUE;
        moveError := TRUE;
        statusState := 6;

    80:
        emergencyPulse := TRUE;
        stopPulse := TRUE;
        stopDone := TRUE;
        expectedStep := 300;

    81:
        expectedStep := 900;
        checkAlarm := TRUE;

    82:
        stopOwnsPosition := FALSE;
        resetPulse := TRUE;
        expectedStep := 400;
    83:
        statusState := 0;
        expectedStep := 10;
        nextPhase := 35;
        IF testScenario = 44 THEN
            checkIdleOutputs := TRUE;
            nextPhase := 999;
        END_IF;

    90: (* Receipt for the new zero-end command accepted in phase 42. *)
        statusState := 6;
        moveBusy := FALSE;
        movePos := TRUE;
        moveEnd := TRUE;
        expectedStopped := TRUE;
        nextPhase := 999;

    91,92: (* Move retained an earlier terminal record, but the fresh axis
              status shows a different command running when we first read it. *)
        axisCommandID := UDINT#9001;
        axisCommandKind := 2;
        movePos := TRUE;
        moveEnd := TRUE;
        moveBusy := FALSE;
        IF phase = 92 THEN
            statusState := 6;
            nextPhase := 999;
        END_IF;

    95,98: (* Completed position, then repeat Stop again from idle. *)
        stopPulse := TRUE;
        stopDone := TRUE;
        statusState := 6;
        moveBusy := FALSE;
        movePos := TRUE;
        moveEnd := TRUE;
        expectedStep := 200;
        checkStopPins := TRUE;
        expectedStopDone := TRUE;
        expectedStopGuard := UDINT#1001;
        IF testScenario = 43 THEN expectedStopGuard := UDINT#2001; END_IF;

    96,99:
        statusState := 6;
        expectedStep := 10;
        expectedStopped := TRUE;
        IF testScenario = 43 THEN
            nextPhase := 999;
        ELSIF phase = 96 THEN
            nextPhase := 98;
        ELSE
            stopOwnsPosition := TRUE;
            nextPhase := 35;
        END_IF;

    100,101,102,103:
        (* FINISHED throughout: each missing terminal condition separately
           prevents release of an otherwise eligible zero-end segment. *)
        statusState := 6;
        moveBusy := phase = 100;
        movePos := phase <> 102;
        moveEnd := phase <> 101;
        IF phase = 103 THEN
            expectedStopped := TRUE;
            nextPhase := 40;
        END_IF;

    97:
        statusState := 6;
        expectedStep := 900;
        checkAlarm := TRUE;
        nextPhase := 82;

    104: (* Aborted Stop releases its Execute and returns to idle. *)
        expectedStep := 10;
        checkIdleOutputs := TRUE;
        checkStatusTicket := TRUE;
        expectedStatusID := UDINT#9001;
        expectedStatusKind := 2;
        IF testScenario = 39 THEN expectedStatusKind := 5; END_IF;
        IF (testScenario = 37) OR (testScenario = 39) THEN statusState := 6; END_IF;

    105: (* A later external FINISHED cannot revive either ownership claim. *)
        statusState := 6;
        expectedStep := 10;
        checkIdleOutputs := TRUE;
        nextPhase := 999;

    106,107: (* A terminal Move reply can outlive its role as axis owner. *)
        axisCommandID := UDINT#9001;
        axisCommandKind := 2;
        statusState := 6;
        moveBusy := FALSE;
        movePos := TRUE;
        moveEnd := TRUE;
        checkStatusTicket := TRUE;
        expectedStatusID := UDINT#9001;
        expectedStatusKind := 2;
        IF phase = 107 THEN nextPhase := 999; END_IF;

    108: (* Emergency Stop starts without limiting which owner it can stop. *)
        emergencyPulse := TRUE;
        stopBusy := TRUE;
        expectedStep := 300;
        checkEmergencyStopPins := TRUE;
        expectedStopID := UDINT#2001;
        expectedStopBusy := TRUE;

    109: (* Another source admits a Move while EStop was waiting for Done. *)
        axisCommandID := UDINT#9001;
        axisCommandKind := 2;
        moveBusy := FALSE;
        moveAborted := TRUE;
        stopBusy := TRUE;
        expectedStep := 300;
        checkEmergencyStopPins := TRUE;
        expectedStopID := UDINT#2001;
        expectedStopAborted := TRUE;
        checkStatusTicket := TRUE;
        expectedStatusID := UDINT#9001;
        expectedStatusKind := 2;

    110: (* Consume the emergency abort while the replacement is FINISHED. *)
        statusState := 6;
        moveBusy := FALSE;
        moveAborted := TRUE;
        expectedStep := 900;
        checkEmergencyAlarm := TRUE;
        nextPhase := 82;

    111:
        statusValid := FALSE;
        statusState := 0;
        expectedStep := 10;
        nextPhase := 112;

    112:
        statusState := 0;
        axisCommandID := UDINT#0;
        axisCommandKind := 0;
        expectedStep := 10;
        IF testScenario = 26 THEN nextPhase := 113; ELSE nextPhase := 36; END_IF;

    113:
        stopPulse := TRUE;
        stopDone := TRUE;
        statusState := 0;
        expectedStep := 200;
        checkStopPins := TRUE;
        expectedStopDone := TRUE;
        nextPhase := 114;

    114:
        statusState := 0;
        expectedStep := 10;
        IF testScenario = 11 THEN
            axisCommandID := UDINT#9001;
            axisCommandKind := 2;
            nextPhase := 112;
        ELSE
            expectedStopped := TRUE;
            nextPhase := 36;
        END_IF;

ELSE
    testFailure := 2;
END_CASE;

(* Keep the physical feedback settled across the completion readback scans. *)
IF (statusState = 0) OR (statusState = 6) THEN
    statusVelocityRef := 0.0;
    IF ((phase < 21) OR (phase > 25)) AND (phase <> 32) THEN
        axisRef.rActVelocity := 0.0;
    END_IF;
END_IF;

dut(stHydAxisRef := axisRef, bStart := startPulse, bStop := stopPulse,
    bEStop := emergencyPulse, bReset := resetPulse, uiMode := mode,
    uiDir := 0, uiPres := 100, uiSpd := 500, uiEndSpd := endSpeed,
    udiPos := 10000, uiAcc := 100, uiDec := 100, bFlowPctMode := flowPercentMode);

IF testFailure = 0 THEN
    IF (expectedStep >= 0) AND (axisRef.iStep <> expectedStep) THEN
        testFailure := 3;
    ELSIF posStarts <> expectedPosStarts THEN
        testFailure := 4;
    ELSIF velStarts <> expectedVelStarts THEN
        testFailure := 5;
    ELSIF presStarts <> expectedPresStarts THEN
        testFailure := 6;
    ELSIF dut.bSegmentStopped <> expectedStopped THEN
        testFailure := 7;
    ELSIF checkReached AND NOT (dut.bPositionReached AND dut.bDone AND dut.bBusy) THEN
        testFailure := 8;
    ELSIF checkAlarm AND NOT dut.bAlarm THEN
        testFailure := 9;
    ELSIF checkMoveLevel AND ((actualPosExecute <> expectedMoveLevel)
            OR actualVelExecute OR actualPresExecute) THEN
        testFailure := 10;
    ELSIF (testScenario = 31) AND (((phase = 10) AND (actualPumpFlowPercent <> 0.0))
            OR ((phase = 42) AND ((ABS(actualPumpFlowPercent - 50.0) > 0.001)
            OR (ABS(actualEndVelocity - 16.0) > 0.001)))) THEN
        testFailure := 11;
    ELSIF checkIdleOutputs AND (dut.bBusy OR dut.bDone OR dut.bAlarm) THEN
        testFailure := 12;
    ELSIF checkEmergencyAlarm AND (NOT dut.bAlarm OR (dut.dwAlarmID <> DWORD#16#0000FFFF)) THEN
        testFailure := 13;
    END_IF;
END_IF;
IF testFailure = 0 THEN
    phase := nextPhase;
    testFinished := phase = 999;
END_IF;
END_PROGRAM
