CONFIGURATION HydAxisScan
VAR_GLOBAL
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
    stopAdmissions : UINT;
    posStarts : UINT;
    velStarts : UINT;
    presStarts : UINT;
    actualPosExecute : BOOL;
    actualVelExecute : BOOL;
    actualPresExecute : BOOL;
    actualPumpFlowPercent : REAL;
    actualEndVelocity : REAL;
    fixtureMaxVelocity : REAL;
    testScenario : INT;
    testScan : INT;
    testFailure : INT;
    testFinished : BOOL;
END_VAR
RESOURCE ScanResource ON PLC
    TASK ScanTask(INTERVAL := T#1ms, PRIORITY := 0);
    PROGRAM ScanTest WITH ScanTask : PRG_HydAxisSegmentStoppedTest;
END_RESOURCE
END_CONFIGURATION
