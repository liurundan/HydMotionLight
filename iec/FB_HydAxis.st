FUNCTION_BLOCK FB_CalcAxisMaxSpeed
  VAR_INPUT
    rAreaExtendSide : REAL;
    rAreaRetractSide : REAL;
    rPumpMaxRPM : REAL := 1800;
    rPumpDisplacement : REAL := 50;
    iMechanismType : SINT := 0;
  END_VAR
  VAR_OUTPUT
    rMaxSpeedExtend : REAL;
    rMaxSpeedRetract : REAL;
    bValid : BOOL;
  END_VAR
  VAR
    rMaxFlowRate_cc : REAL;
    rCoeff : REAL := 16.667;
    rKVelocityRateExtend : REAL := 0.73;
    rKVelocityRateRetract : REAL := 1.18;
  END_VAR


  // 1. 默认状态为无效
  bValid := FALSE;

  // 2. 参数有效性检查 (面积必须大于0，防止除零)
  IF (rAreaExtendSide <= 0.0) OR (rAreaRetractSide <= 0.0) OR
     (rPumpMaxRPM < 0.0) OR (rPumpDisplacement <= 0.0) THEN

      rMaxSpeedExtend  := 0.0;
      rMaxSpeedRetract := 0.0;

  ELSE
      bValid := TRUE;

      // 3. 计算油泵最大流量
      // 结果单位为 cc/min (立方厘米/分)=mL/min
      rMaxFlowRate_cc := rPumpDisplacement * rPumpMaxRPM;

      // 4. 计算伸出最大速度
      // 公式: (流量 cc/min * 1000) / (面积 mm² * 60)
      // 简化为: 流量 * 16.667 / 面积
      rMaxSpeedExtend := (rMaxFlowRate_cc * rCoeff) / rAreaExtendSide;

      // 5. 计算缩回最大速度
      rMaxSpeedRetract := (rMaxFlowRate_cc * rCoeff) / rAreaRetractSide;

      IF iMechanismType = 1 THEN
        rMaxSpeedExtend  := rMaxSpeedExtend * rKVelocityRateExtend; // kv=f(Xm),变速比是动模板位置的函数
        rMaxSpeedRetract := rMaxSpeedRetract * rKVelocityRateRetract;
      END_IF;
  END_IF;
END_FUNCTION_BLOCK

FUNCTION IS_BIT_TRUE : BOOL
  VAR_INPUT
    Data : WORD;
    BitPos : INT;
  END_VAR
  VAR
    constData : WORD := 16#0001;
  END_VAR

  // 位数超范围时直接返回 FALSE（也可增加 Error 输出）
  IF (BitPos < 0) OR (BitPos > 15) THEN
      IS_BIT_TRUE := FALSE;
  ELSE
      IS_BIT_TRUE := (SHR(Data, BitPos) AND constData ) = 16#0001;
  END_IF
END_FUNCTION

FUNCTION_BLOCK FB_HydAxis
  VAR_IN_OUT
    stHydAxisRef : ST_HydAxisRef;
  END_VAR
  VAR_INPUT
    bStart : BOOL;
    bStop : BOOL;
    bEStop : BOOL;
    bReset : BOOL;
    uiDir : UINT;
    uiMode : UINT;
    uiPres : UINT;
    uiSpd : UINT;
    uiEndSpd : UINT;
    udiPos : UDINT;
    uiForce : UINT;
    uiAcc : UINT;
    uiDec : UINT;
    uiJerk : UINT;
    uiPressureAccTime : UINT;
    bFlowPctMode : BOOL := TRUE;   // 曲肘轴：TRUE = 速度百分比按泵流量；FALSE = 旧段标尺（A/B 对比与回退）
  END_VAR
  VAR_OUTPUT
    bBusy : BOOL;
    bDone : BOOL;
    bPositionReached : BOOL;
    bInVelocity : BOOL;
    bInPressure : BOOL;
    bPressureLimited : BOOL;   // 速度类段限压 PI 正在接管（实际压力达到 uiPres），工艺层据此判堵转
    bAlarm : BOOL;
    bStandStillOrAllowUpdate : BOOL;
    dwAlarmID : DWORD;
    bSegmentStopped : BOOL := FALSE;
  END_VAR
  VAR CONSTANT
    cAxisIdle : UINT := 0;       // HYD_STATUS_IDLE
    cAxisFinished : UINT := 6;   // HYD_STATUS_FINISHED
    cAxisFault : UINT := 7;      // HYD_STATUS_FAULT
    cContinuousAbsolute : INT := 2;
    cStopCommand : INT := 5;
  END_VAR
  VAR
    iStep : INT;
    fbCreate : HYD_CreateMotion;
    fbMoveContAbs : HYD_MoveContinuousAbsolute;
    fbMoveVel : HYD_MoveVelocity;
    fbPresHdl : HYD_PressureHandle;
    fbStop : HYD_Stop;
    fbEStop : HYD_Stop;
    fbReset : HYD_Reset;
    fbReadFB : HYD_ReadSimFeedback;
    fbHYD_WriteParameter : HYD_WriteParameter;
    fbHYD_SetAxisFeedback : HYD_SetAxisFeedback;
    fbCalcMaxSpeed : FB_CalcAxisMaxSpeed;
    fbHYD_ConfigureToggleMechanism : HYD_ConfigureToggleMechanism;
    siAxisId : SINT;
    rTrigStart : R_TRIG;
    rTrigStop : R_TRIG;
    rTrigEStop : R_TRIG;
    rTrigReset : R_TRIG;
    rTrigDone : R_TRIG;
    uiActiveMode : UINT;
    uiStartMode : UINT;
    uiSentMode : UINT;
    uiPrevSentMode : UINT;
    bCmdExecute : BOOL;
    bRestartPending : BOOL;
    bMoveRising : BOOL;
    bMotionAccepted : BOOL;
    bPositionOwned : BOOL;
    bZeroEndOwned : BOOL;
    bStoppedLatched : BOOL;
    bIdleStopAck : BOOL := FALSE;
    bAxisOK : BOOL;
    bNaturalComplete : BOOL;
    bMoveCompleteReceipt : BOOL;
    bStopStarting : BOOL;
    bStopReturning : BOOL;
    bStopForPosition : BOOL;
    bStopForService : BOOL;
    udiPositionCommandID : UDINT;
    udiPositionStopID : UDINT;
    udiStopExpectedID : UDINT;
    bPositionTicketCurrent : BOOL;
    bStopTicketCurrent : BOOL;
    bSegmentTicketCurrent : BOOL;
    bStopRefreshTried : BOOL;
    iDir : SINT;
    iMechBaseClass : SINT := 0;
    rPos : REAL;
    rVel : REAL;
    rEndVel : REAL;
    rPres : REAL;
    rFlowPercent : REAL;
    bFBError : BOOL;
    wFBErrorID : WORD;
    iDoneCnt : INT := 0;
    iAxisState : UINT := 0;
    rMaxSpeed : REAL;
    rPosition : REAL;
	rVeloctityRef : REAL;
	rFlowRef : REAL;
	rPressureRef : REAL;
    rCycle : REAL;
    rCycleTimeMs : REAL := 1.0;
    rEmergencyStopTimeMs : REAL := 100.0;
    fbHYD_ReadStatus : HYD_ReadStatus;
    bConfig : BOOL;
    fbMaxVel : HYD_ReadMaxTemplateVelocity;   // toggle: segment speed scale
    rMaxSpeedSeg : REAL;                      // mm/s, latched on segment start
    bScaleOk : BOOL := TRUE;
    bFlowPctSeg : BOOL;                       // 段启动沿锁存的本段模式
    rPumpFlowPct : REAL;                      // 传给 PUMPFLOWPERCENT 的泵流量百分比
    rToggleVelCap : REAL := 700.0;            // mm/s：百分比模式下动模板速度安全上限（> 泵满流量最小速比处开模 687mm/s）
    rVelContAbs : REAL;                       // fbMoveContAbs 专用速度：百分比模式取安全上限，否则同 rVel
  END_VAR

  METHOD PUBLIC SetVelocityToFlowGain : BOOL
    VAR_INPUT
      rVelToFlowGain : REAL;
    END_VAR
    VAR
      iParamterIndex : INT := 5;
    END_VAR
    fbHYD_WriteParameter( AXISID := siAxisId, EXECUTE := FALSE);
    fbHYD_WriteParameter( AXISID := siAxisId, EXECUTE := TRUE,
                          PARAMETERNUMBER := iParamterIndex, VALUE := REAL_TO_LREAL(rVelToFlowGain) );

    SetVelocityToFlowGain := fbHYD_WriteParameter.Done;
  END_METHOD

  METHOD PUBLIC SetPidType : BOOL
    VAR_INPUT
      rTypePID : REAL;
    END_VAR
    VAR
      iParamterIndex : INT := 25;
    END_VAR
    fbHYD_WriteParameter( AXISID := siAxisId, EXECUTE := FALSE);
    fbHYD_WriteParameter( AXISID := siAxisId, EXECUTE := TRUE,
                          PARAMETERNUMBER := iParamterIndex, VALUE := REAL_TO_LREAL(rTypePID) );
    SetPidType := fbHYD_WriteParameter.Done;
  END_METHOD

  METHOD PUBLIC SetParameter : BOOL
    VAR_INPUT
      iIndex : INT;
      rValue : REAL;
    END_VAR
    fbHYD_WriteParameter( AXISID := siAxisId, EXECUTE := FALSE);
    fbHYD_WriteParameter( AXISID := siAxisId, EXECUTE := TRUE,
                          PARAMETERNUMBER := iIndex, VALUE := REAL_TO_LREAL(rValue) );
    SetParameter := fbHYD_WriteParameter.Done;
  END_METHOD

  METHOD PUBLIC SetCylinderConfig : BOOL
    VAR_INPUT
      rExtendArea : REAL;
      rRetractArea : REAL;
    END_VAR
    VAR
      iCylinderExtendArea : INT := 31;
      iCylinderRetractArea : INT := 32;
    END_VAR
    fbHYD_WriteParameter( AXISID := siAxisId, EXECUTE := FALSE);
    fbHYD_WriteParameter( AXISID := siAxisId, EXECUTE := TRUE,
                          PARAMETERNUMBER := iCylinderExtendArea, VALUE := REAL_TO_LREAL(rExtendArea) );

    SetCylinderConfig := fbHYD_WriteParameter.Done;

    IF NOT SetCylinderConfig THEN
      RETURN;
    END_IF;

    fbHYD_WriteParameter( AXISID := siAxisId, EXECUTE := FALSE);
    fbHYD_WriteParameter( AXISID := siAxisId, EXECUTE := TRUE,
                          PARAMETERNUMBER := iCylinderRetractArea, VALUE := REAL_TO_LREAL(rRetractArea) );


    SetCylinderConfig := fbHYD_WriteParameter.Done;
  END_METHOD

  METHOD PUBLIC SetToggleMechanism : BOOL
    VAR_INPUT
      iAxis : SINT;
      iType : SINT;
    END_VAR

    IF iAxis <> -1 AND iType = 3 THEN
      fbHYD_ConfigureToggleMechanism(
         AXISID := iAxis,
         EXECUTE := TRUE,
         LR := 190,
         LF := 260,
         LPF := 150,
         LPK := 100,
         LD := 70,
         HF := 150,
         HM := 110,
         DC := 435,
         SM := 210,
         XHANDOFF := 0,
         SIGMA_K := -1,
         SIGN_B := -1,
         TAU_S := -1,
         SIGMA_C := -1 );
    END_IF;

    IF iAxis <> -1 AND iType = 105 THEN
      fbHYD_ConfigureToggleMechanism(
         AXISID := iAxis,
         EXECUTE := TRUE,
         LR := 260,
         LF := 323,
         LPF := 190,
         LPK := 100,
         LD := 125,
         HF := 200,
         HM := 170,
         DC := 580,
         SM := 450,
         XHANDOFF := 0,
         SIGMA_K := -1,
         SIGN_B := -1,
         TAU_S := -1,
         SIGMA_C := -1 );
    END_IF;

    IF iAxis <> -1 AND iType = 1 THEN
      SetToggleMechanism := TRUE;
    ELSE
      SetToggleMechanism := NOT fbHYD_ConfigureToggleMechanism.ERROR AND fbHYD_ConfigureToggleMechanism.DONE;
    END_IF;
  END_METHOD

  METHOD PUBLIC SetPumpConfig : BOOL
    VAR_INPUT
      rDisplacementCCRev : REAL;
      rMaxSpeedRPM : REAL;
    END_VAR
    VAR
      rEfficiency : REAL := 0.95;
    END_VAR
    fbHYD_WriteParameter( AXISID := siAxisId, EXECUTE := FALSE);
    fbHYD_WriteParameter( AXISID := siAxisId, EXECUTE := TRUE,
                          PARAMETERNUMBER := 28, VALUE := REAL_TO_LREAL(rDisplacementCCRev) );

    SetPumpConfig := fbHYD_WriteParameter.Done;
    IF NOT SetPumpConfig THEN
      RETURN;
    END_IF;

    fbHYD_WriteParameter( AXISID := siAxisId, EXECUTE := FALSE);
    fbHYD_WriteParameter( AXISID := siAxisId, EXECUTE := TRUE,
                          PARAMETERNUMBER := 30, VALUE := REAL_TO_LREAL(rMaxSpeedRPM) );


    SetPumpConfig := fbHYD_WriteParameter.Done;
    IF NOT SetPumpConfig THEN
      RETURN;
    END_IF;

    fbHYD_WriteParameter( AXISID := siAxisId, EXECUTE := FALSE);
    fbHYD_WriteParameter( AXISID := siAxisId, EXECUTE := TRUE,
                          PARAMETERNUMBER := 29, VALUE := REAL_TO_LREAL(rEfficiency) );


    SetPumpConfig := fbHYD_WriteParameter.Done;
    IF NOT SetPumpConfig THEN
      RETURN;
    END_IF;
  END_METHOD

  // 仅作监视调试使用
  stHydAxisRef.uiDir := uiDir;
  stHydAxisRef.udiPos := udiPos;
  stHydAxisRef.uiSpd := uiSpd;
  stHydAxisRef.uiEndSpd := uiEndSpd;
  stHydAxisRef.uiPres := uiPres;

  //--- 1. 边沿检测 & 参数映射 ---
  rTrigStart(CLK := bStart);
  rTrigStop(CLK := bStop);
  rTrigEStop(CLK := bEStop);
  rTrigReset(CLK := bReset);
  rTrigDone(CLK := fbMoveContAbs.InEndVelocity);

  uiStartMode := 0;
  bStopStarting := FALSE;
  bStopReturning := FALSE;
  IF (iStep = 100) OR (iStep = 105) OR (iStep = 200) THEN
      CASE uiActiveMode OF
          1: bFBError := fbMoveContAbs.ERROR; wFBErrorID := fbMoveContAbs.ERRORID;
          2: bFBError := fbMoveVel.ERROR; wFBErrorID := fbMoveVel.ERRORID;
          3: bFBError := fbPresHdl.ERROR; wFBErrorID := fbPresHdl.ERRORID;
      END_CASE;
      IF bFBError THEN
          bAlarm := TRUE;
          dwAlarmID := wFBErrorID;
      END_IF;
  END_IF;

  //--- 2. 状态机主逻辑 ---
  CASE iStep OF

      0: // 初始化
          iMechBaseClass := 0;

          IF IS_BIT_TRUE( SINT_TO_WORD(stHydAxisRef.iMechanismType),0 ) THEN
            iMechBaseClass := 1;
          END_IF;
          fbCreate(USE_SIMULATION := stHydAxisRef.bSimulation, MECHANISM_TYPE:= iMechBaseClass);
          IF fbCreate.DONE THEN
              siAxisId := fbCreate.AXISID;
              stHydAxisRef.iAxisID := siAxisId;
              SetVelocityToFlowGain(stHydAxisRef.rVelToFlowGain);
              SetPidType( SINT_TO_REAL(stHydAxisRef.iTypePressurePID) );
              SetCylinderConfig(stHydAxisRef.rCylinderExtendArea, stHydAxisRef.rCylinderRetractArea );
              fbCalcMaxSpeed(stHydAxisRef.rCylinderExtendArea, stHydAxisRef.rCylinderRetractArea, 1700, 50, stHydAxisRef.iMechanismType );

              stHydAxisRef.rMaxSpeedExtend  := fbCalcMaxSpeed.rMaxSpeedExtend;
              stHydAxisRef.rMaxSpeedRetract := fbCalcMaxSpeed.rMaxSpeedRetract;

              IF stHydAxisRef.iMechanismType >= 100 THEN // horizontal machine
                SetPumpConfig(50, 1700);
              END_IF;

              // 参数 35：液压纯滞后补偿 ms；参数 36：终速 0 停稳速度阈值 mm/s（0 = 不写，保持库默认）
              IF stHydAxisRef.rResponseDelayMs > 0.0 THEN
                SetParameter(35, stHydAxisRef.rResponseDelayMs);
              END_IF;
              IF stHydAxisRef.rZeroEndSettleVelocity > 0.0 THEN
                SetParameter(36, stHydAxisRef.rZeroEndSettleVelocity);
              END_IF;

              // 压力闭环二自由度（spec 2026-11-23 §7）：参数 34 ksys bar/rpm、37 Kq bar/s/rpm、
              // 38 制动时间 ms、39 泵每转纹波次数、11/14 PI 增益；0 = 不写，保持库默认（Kq = 0 走旧路径）
              IF stHydAxisRef.rPressureKsys > 0.0 THEN
                SetParameter(34, stHydAxisRef.rPressureKsys);
              END_IF;
              IF stHydAxisRef.rPressureKq > 0.0 THEN
                SetParameter(37, stHydAxisRef.rPressureKq);
              END_IF;
              IF stHydAxisRef.rPressureBrakeTimeMs > 0.0 THEN
                SetParameter(38, stHydAxisRef.rPressureBrakeTimeMs);
              END_IF;
              IF stHydAxisRef.rPumpRippleOrder > 0.0 THEN
                SetParameter(39, stHydAxisRef.rPumpRippleOrder);
              END_IF;
              IF stHydAxisRef.rPressureKp > 0.0 THEN
                SetParameter(11, stHydAxisRef.rPressureKp);
              END_IF;
              IF stHydAxisRef.rPressureKi > 0.0 THEN
                SetParameter(14, stHydAxisRef.rPressureKi);
              END_IF;
              // 速度段限压 PI（spec 2026-11-26 §5）：参数 40 Kp L/min/bar、41 Ki L/min/(bar·s)；0 = 不写，保持库默认
              IF stHydAxisRef.rPressureLimitKp > 0.0 THEN
                SetParameter(40, stHydAxisRef.rPressureLimitKp);
              END_IF;
              IF stHydAxisRef.rPressureLimitKi > 0.0 THEN
                SetParameter(41, stHydAxisRef.rPressureLimitKi);
              END_IF;
              IF stHydAxisRef.rPressureReliefSpeedRpm > 0.0 THEN
                SetParameter(42, stHydAxisRef.rPressureReliefSpeedRpm);
              END_IF;
              IF stHydAxisRef.rPressureIntegralLimit > 0.0 THEN
                SetParameter(16, stHydAxisRef.rPressureIntegralLimit);
              END_IF;
              // 锁模高压推进/交接与反馈陷波（spec 2026-12-05）：43 陷波中心 Hz，44 推进门槛 bar；0 = 不写，保持库默认关闭
              IF stHydAxisRef.rPressureNotchHz > 0.0 THEN
                SetParameter(43, stHydAxisRef.rPressureNotchHz);
              END_IF;
              IF stHydAxisRef.rPressurePushMinBar > 0.0 THEN
                SetParameter(44, stHydAxisRef.rPressurePushMinBar);
              END_IF;
              // 压力段运动流量前馈（docs/data_deg/bug3/105_PI低压模保提速方案.md）：45 运动判定阈值 mm/s，
              // 目标压力 < 参数 44 且轴沿运动方向运动时补流到本段流量上限；0 = 不写，保持库默认关闭
              IF stHydAxisRef.rPressureMotionMinVel > 0.0 THEN
                SetParameter(45, stHydAxisRef.rPressureMotionMinVel);
              END_IF;
              // 速度段限压制动交接（spec 2026-12-10 §4.7）：46 制动余量 bar，47 制动前馈 Kq bar/s/rpm（0 = 用参数 37）；
              // 0 = 不写，保持库默认关闭
              IF stHydAxisRef.rPressureLimitBrakeBar > 0.0 THEN
                SetParameter(46, stHydAxisRef.rPressureLimitBrakeBar);
              END_IF;
              IF stHydAxisRef.rPressureLimitKq > 0.0 THEN
                SetParameter(47, stHydAxisRef.rPressureLimitKq);
              END_IF;
              // 参数 49：Stop 斜坡参考速度 mm/s（spec 2026-12-19）；曲肘轴取工艺层最大速度，0 = 不写，保持库默认关闭
              IF iMechBaseClass = 1 AND stHydAxisRef.rMaxSpeed > 0.0 THEN
                SetParameter(49, stHydAxisRef.rMaxSpeed);
              END_IF;
              IF iMechBaseClass = 1 THEN
                iStep := 1;
              ELSE
                iStep := 10;
              END_IF;

          ELSIF fbCreate.ERROR THEN
              bAlarm := TRUE; dwAlarmID := 16#00000001; iStep := 900;
          END_IF;

      1:
          bConfig := SetToggleMechanism(siAxisId, stHydAxisRef.iMechanismType );
          IF bConfig THEN
            iStep := 10;
          ELSIF fbHYD_ConfigureToggleMechanism.ERROR THEN
            bAlarm := TRUE; dwAlarmID := fbHYD_ConfigureToggleMechanism.ERRORID; iStep := 900;
          END_IF;


      10: // 空闲
          bCmdExecute := FALSE;
          bDone := FALSE;
          IF rTrigEStop.Q THEN
              iStep := 300;
          ELSIF rTrigStop.Q THEN
              iStep := 200;
              bStopStarting := TRUE;
          ELSIF rTrigReset.Q AND bAlarm THEN
              iStep := 400;
          ELSIF rTrigStart.Q AND uiMode >= 1 AND uiMode <= 3 THEN
              uiStartMode := uiMode;
          END_IF;

      100, 105: // 运行与同模式换段
          IF rTrigEStop.Q THEN
              bRestartPending := FALSE;
              bCmdExecute := uiPrevSentMode <> 0;
              iStep := 300;
          ELSIF rTrigStop.Q THEN
              bRestartPending := FALSE;
              bCmdExecute := uiPrevSentMode <> 0;
              iStep := 200;
              bStopStarting := TRUE;
          ELSIF bAlarm THEN
              bRestartPending := FALSE;
              bCmdExecute := FALSE;
              iStep := 900;
          ELSIF iStep = 105 THEN
              bCmdExecute := FALSE;
              bDone := FALSE;
              iStep := 100;
          ELSIF rTrigStart.Q AND uiMode >= 1 AND uiMode <= 3 THEN
              uiStartMode := uiMode;
              IF uiMode = uiActiveMode THEN
                  bRestartPending := TRUE;
                  iStep := 105;
              ELSE
                  bRestartPending := FALSE;
              END_IF;
          ELSIF bRestartPending THEN
              bCmdExecute := TRUE;
          END_IF;

      200: // 正常停止：CASE 读上一拍回执，退出时统一调用区才撤销 Execute。
          IF rTrigEStop.Q THEN
              bCmdExecute := FALSE;
              iStep := 300;
          ELSIF fbStop.ERROR THEN
              bAlarm := TRUE; dwAlarmID := fbStop.ERRORID; iStep := 900;
              bCmdExecute := FALSE;
          ELSIF bAlarm OR (fbHYD_ReadStatus.Valid AND (iAxisState = cAxisFault)) THEN
              bAlarm := TRUE; iStep := 900;
              bCmdExecute := FALSE;
          ELSIF fbStop.CommandAborted THEN
              bStoppedLatched := FALSE;
              bStopForPosition := FALSE;
              bStopForService := FALSE;
              bStopReturning := TRUE;
              bCmdExecute := FALSE;
              iStep := 10;
          ELSIF fbStop.Done AND fbHYD_ReadStatus.Valid THEN
              bIdleStopAck := (uiActiveMode = 0) AND (iAxisState = cAxisIdle)
                  AND (fbStop.CommandID = 0) AND (fbHYD_ReadStatus.COMMANDID = 0);
              IF bStopForPosition AND bZeroEndOwned AND (fbStop.CommandID = 0) AND bPositionTicketCurrent
                  AND NOT bStoppedLatched AND (iAxisState = cAxisFinished)
                  AND (uiPrevSentMode = 1) AND NOT bStopRefreshTried THEN
                  // Stop 首拍已 Done，允许仍为高的原 Move 再读一次自己的完成记录。
                  bStopRefreshTried := TRUE;
              ELSE
                  IF bStopForPosition AND (iAxisState = cAxisFinished) AND
                      ((bStopTicketCurrent AND (fbStop.CommandID = udiPositionStopID))
                       OR ((fbStop.CommandID = 0) AND bZeroEndOwned AND bPositionTicketCurrent
                           AND (uiPrevSentMode = 0))) THEN
                      bStoppedLatched := TRUE;
                  END_IF;
                  // 速度/压力段由本次 Stop 停稳：位置段归属为空，但票与轴状态同样成立才锁存。
                  IF bStopForService AND (iAxisState = cAxisFinished) AND bStopTicketCurrent
                      AND (fbStop.CommandID = udiPositionStopID) THEN
                      bStoppedLatched := TRUE;
                  END_IF;
                  bPositionOwned := FALSE;
                  bZeroEndOwned := FALSE;
                  bStopForPosition := FALSE;
                  bStopForService := FALSE;
                  bStopReturning := TRUE;
                  bCmdExecute := FALSE;
                  iStep := 10;
              END_IF;
          END_IF;

      300: // 急停
          IF fbEStop.DONE OR fbEStop.ERROR OR fbEStop.CommandAborted THEN
              bAlarm := TRUE; dwAlarmID := 16#0000FFFF; iStep := 900;
              bCmdExecute := FALSE;
          END_IF;

      400: // 报警复位
          IF fbReset.DONE THEN
              bAlarm := FALSE; dwAlarmID := 0; bCmdExecute := FALSE;
              bScaleOk := TRUE;
              IF iMechBaseClass = 1 AND NOT bConfig THEN
                  // 机构未配置成功：撤销 EXECUTE 后回第 1 步重试，禁止带默认几何运行
                  fbHYD_ConfigureToggleMechanism(AXISID := siAxisId, EXECUTE := FALSE);
                  iStep := 1;
              ELSE
                  iStep := 10;
              END_IF;
          ELSIF fbReset.ERROR THEN
              bAlarm := TRUE; dwAlarmID := fbReset.ERRORID; iStep := 900;
          END_IF;

      900: // 报警等待
          IF rTrigReset.Q THEN
              iStep := 400;
          END_IF;

  END_CASE;

  rPos  := UDINT_TO_REAL(udiPos)*0.01;  //位置设定
  iDir := uiDir;

  // 曲肘轴：在仲裁通过的外部 Start 沿锁存本段模式与速度标尺。
  //  百分比模式（MoveContinuousAbsolute）：标尺取目标点泵满流量速度，rEndVel = 目标点处 uiEndSpd% 流量的速度；
  //  旧模式：标尺取本段区间最坏速比处泵满流量速度（MoveVelocity 始终用旧模式）。
  IF uiStartMode <> 0 THEN
      bScaleOk := TRUE;
      bFlowPctSeg := bFlowPctMode AND iMechBaseClass = 1 AND uiStartMode = 1;
      IF iMechBaseClass = 1 AND (uiStartMode = 1 OR uiStartMode = 2) THEN
          fbMaxVel(AXISID := siAxisId, ENABLE := TRUE,
                   XFROM := SEL(bFlowPctSeg, stHydAxisRef.rActPosition, rPos),
                   XTO := SEL(uiStartMode = 1, stHydAxisRef.rActPosition, rPos),
                   DIRECTION := iDir);
          bScaleOk := fbMaxVel.VALID AND NOT fbMaxVel.ERROR;
          IF bScaleOk THEN
              rMaxSpeedSeg := fbMaxVel.MAXVELOCITY;
          END_IF;
      END_IF;
      IF bScaleOk THEN
          uiActiveMode := uiStartMode;
          bCmdExecute := TRUE;
          IF iStep <> 105 THEN
              iStep := 100;
          END_IF;
      ELSE
          bAlarm := TRUE;
          dwAlarmID := fbMaxVel.ERRORID;
          bRestartPending := FALSE;
          bCmdExecute := FALSE;
          iStep := 900;
      END_IF;
  END_IF;

  IF iMechBaseClass = 1 THEN
      rMaxSpeed := rMaxSpeedSeg;
  ELSE
      rMaxSpeed := stHydAxisRef.rMaxSpeed;   // 直压轴保持原标尺
  END_IF;

  rPres := MAX(UINT_TO_REAL(uiPres), 0.0)*0.1;   //压力设定 bar
  rVel  := UINT_TO_REAL(uiSpd)*0.1*0.01*rMaxSpeed;  //速度设定（MoveVelocity 与旧模式）
  IF bFlowPctSeg THEN
      rPumpFlowPct := LIMIT(0.0, UINT_TO_REAL(uiSpd)*0.1, 100.0);
      rVelContAbs := SEL(rPumpFlowPct > 0.0, 0.0, rToggleVelCap);   // uiSpd = 0 保持库端拒绝零速
  ELSE
      rPumpFlowPct := 0.0;
      rVelContAbs := rVel;
  END_IF;
  rEndVel := UINT_TO_REAL(SEL(bFlowPctSeg, uiEndSpd, MIN(uiEndSpd, uiSpd)))*0.1*0.01*rMaxSpeed;  //终点速度（百分比模式不超过本段流量）
  rFlowPercent := UINT_TO_REAL(uiSpd)*0.1;
  rFlowPercent := LIMIT(5, rFlowPercent, 100);

  //--- 3. 底层 FB 统一调用区 ---
  rCycle := rCycle + rCycleTimeMs * 0.001;
  fbHYD_SetAxisFeedback(
       AXISID := siAxisId,
       ENABLE := 1,
       ACT_POSITION := stHydAxisRef.rActPosition,
       ACT_VELOCITY := stHydAxisRef.rActVelocity,
       ACT_FLOW := 0,
       ACT_PRESSURE := stHydAxisRef.rActPressure,
       TIMESTAMP := rCycle
  );

  uiSentMode := 0;
  IF bCmdExecute THEN
      uiSentMode := uiActiveMode;
  END_IF;
  bMoveRising := (uiSentMode = 1) AND (uiPrevSentMode <> 1);

  fbMoveContAbs(
      AXISID := siAxisId,
      EXECUTE := uiSentMode = 1,
      POSITION := rPos,
      VELOCITY := rVelContAbs,
      ENDVELOCITY := rEndVel,
      ENDVELOCITYDIRECTION := iDir,
      ACCELERATION := UINT_TO_REAL(uiAcc),
      DECELERATION := UINT_TO_REAL(uiDec),
      JERK := 0.0,
      DIRECTION := iDir,
      ADAPTENDVELTOAVOIDOVERSHOOT := TRUE,
      PRESSURELIMIT := rPres,
      PUMPFLOWPERCENT := rPumpFlowPct
  );

  fbMoveVel(
      AXISID := siAxisId, EXECUTE := uiSentMode = 2,
      CONTINUOUSUPDATE := TRUE, VELOCITY := rVel,
      ACCELERATION := UINT_TO_REAL(uiAcc), DECELERATION := UINT_TO_REAL(uiDec), JERK := 0.0, DIRECTION := iDir, BUFFERMODE := 0,PRESSURELIMIT := rPres);

  fbPresHdl(
      AXISID := siAxisId,
      EXECUTE := uiSentMode = 3,
      CONTINUOUSUPDATE := TRUE,
      PRESSURE := rPres,
      PRESSURERAMPRATE := UINT_TO_REAL(uiPressureAccTime),
      DURATION := 0.0,
      FLOWLIMITPERCENT:=rFlowPercent,
      BUFFERMODE := 0);

  bMotionAccepted := FALSE;
  IF uiSentMode <> uiPrevSentMode THEN
      CASE uiSentMode OF
          1: bMotionAccepted := fbMoveContAbs.Busy AND NOT fbMoveContAbs.Error AND (fbMoveContAbs.CommandID <> 0);
          2: bMotionAccepted := fbMoveVel.Busy AND NOT fbMoveVel.Error;
          3: bMotionAccepted := fbPresHdl.Busy AND NOT fbPresHdl.Error;
      END_CASE;
  END_IF;
  // 本拍若因新的 Start 进入 105，保留下一次同模式换段。
  IF bMotionAccepted THEN
      bRestartPending := (iStep = 105);
      IF bMoveRising THEN
          udiPositionCommandID := fbMoveContAbs.CommandID;
      ELSE
          udiPositionCommandID := 0;
      END_IF;
      udiPositionStopID := 0;
      bPositionOwned := bMoveRising;
      bZeroEndOwned := bPositionOwned AND (ABS(rEndVel) <= 0.001);
      bStoppedLatched := FALSE;
  END_IF;

  IF iStep = 200 THEN
      IF bStopStarting THEN
          // Move 先于本次 Stop 轮询，已丢失的归属不能转给 Stop。
          bStopForPosition := bPositionOwned AND NOT bStoppedLatched
              AND NOT fbMoveContAbs.CommandAborted AND NOT fbMoveContAbs.Error;
          // Move 先于 Stop 轮询：Busy 说明本实例的速度/压力段仍在轴上，没有被别的命令抢走。
          bStopForService := ((uiActiveMode = 2) AND fbMoveVel.Busy AND NOT fbMoveVel.Error)
              OR ((uiActiveMode = 3) AND fbPresHdl.Busy AND NOT fbPresHdl.Error);
          // 抢占可撤销本段完成资格，仍保留最后一次位置段编号，防止迟到的 Stop 停掉其它命令。
          udiStopExpectedID := udiPositionCommandID;
          IF udiPositionStopID <> 0 THEN
              udiStopExpectedID := udiPositionStopID;
          END_IF;
          bStopRefreshTried := FALSE;
      END_IF;
      fbStop(AXISID := siAxisId, EXECUTE := TRUE, DECELERATION := UINT_TO_REAL(uiDec),
             EXPECTEDCOMMANDID := udiStopExpectedID);
      IF bStopStarting AND (bStopForPosition OR bStopForService) AND fbStop.Busy THEN
          udiPositionStopID := fbStop.CommandID;
      END_IF;
  ELSE
      fbStop(AXISID := siAxisId, EXECUTE := FALSE, DECELERATION := UINT_TO_REAL(uiDec));
  END_IF;

  IF iStep = 300 THEN
      fbEStop(AXISID := siAxisId, EXECUTE := TRUE, DECELERATION := rEmergencyStopTimeMs, EXPECTEDCOMMANDID := 0);
  ELSE
      fbEStop(AXISID := siAxisId, EXECUTE := FALSE, DECELERATION := rEmergencyStopTimeMs);
  END_IF;

  IF iStep = 400 THEN
      udiPositionCommandID := 0;
      udiPositionStopID := 0;
      fbReset(AXISID := siAxisId, EXECUTE := TRUE);
  ELSE
      fbReset(AXISID := siAxisId, EXECUTE := FALSE);
  END_IF;

  // 仅作监视调试使用
  IF stHydAxisRef.bSimulation THEN
    fbReadFB(AXISID := siAxisId, ENABLE := TRUE);
    IF fbReadFB.VALID THEN
        stHydAxisRef.rPosition  := fbReadFB.POSITION;
        stHydAxisRef.rVelocity  := fbReadFB.VELOCITY;
        stHydAxisRef.rFlow      := fbReadFB.FLOW;
        stHydAxisRef.rPressure  := fbReadFB.PRESSURE;
    END_IF;
  END_IF;

  fbHYD_ReadStatus(  AXISID := siAxisId,  ENABLE := TRUE, STATE => iAxisState, PRESSUREREFERENCE=>rPressureRef, FLOWREFERENCE=>rFlowRef, VELOCITYREFERENCE=>rVeloctityRef );
  bPressureLimited := fbHYD_ReadStatus.VALID AND fbHYD_ReadStatus.PRESSURELIMITACTIVE AND (iStep = 100 OR iStep = 105);

  // 如果退出 200 的本拍读到故障，不允许在空闲步接受下一条命令。
  IF bStopReturning AND fbHYD_ReadStatus.Valid AND (iAxisState = cAxisFault) THEN
      bAlarm := TRUE;
      iStep := 900;
  END_IF;
  stHydAxisRef.iStep := iStep;

  //--- 4. 状态输出汇总 ---
  bAxisOK := fbHYD_ReadStatus.Valid AND (iAxisState <> cAxisFault) AND NOT bAlarm;
  bPositionTicketCurrent := fbHYD_ReadStatus.Valid AND (udiPositionCommandID <> 0)
      AND (fbHYD_ReadStatus.COMMANDKIND = cContinuousAbsolute) AND (fbHYD_ReadStatus.COMMANDID = udiPositionCommandID);
  bStopTicketCurrent := fbHYD_ReadStatus.Valid AND (udiPositionStopID <> 0)
      AND (fbHYD_ReadStatus.COMMANDKIND = cStopCommand) AND (fbHYD_ReadStatus.COMMANDID = udiPositionStopID);
  bSegmentTicketCurrent := ((udiPositionStopID = 0) AND bPositionTicketCurrent) OR bStopTicketCurrent;
  bMoveCompleteReceipt := (uiSentMode = 1) AND (fbMoveContAbs.CommandID = udiPositionCommandID)
      AND fbMoveContAbs.PositionReached AND fbMoveContAbs.InEndVelocity AND NOT fbMoveContAbs.Busy
      AND NOT fbMoveContAbs.CommandAborted AND NOT fbMoveContAbs.Error;
  // 有效状态与已完成回执矛盾时，轴已有其它命令，之后的 FINISHED 不能恢复本段。
  IF bAlarm OR (fbHYD_ReadStatus.Valid AND (iAxisState = cAxisFault))
      OR (iStep <> 10 AND iStep <> 100 AND iStep <> 105 AND iStep <> 200)
      OR fbMoveContAbs.Error OR fbMoveVel.Error OR fbPresHdl.Error OR fbStop.Error
      OR fbStop.CommandAborted
      OR (((iStep <> 200) OR bStopStarting OR (udiPositionStopID = 0)) AND fbMoveContAbs.CommandAborted)
      OR ((bPositionOwned OR bStoppedLatched) AND fbHYD_ReadStatus.Valid AND NOT bSegmentTicketCurrent)
      OR ((bStoppedLatched OR bMoveCompleteReceipt) AND bAxisOK AND (iAxisState <> cAxisFinished)) THEN
      bStopForPosition := FALSE;
      bStopForService := FALSE;
      bPositionOwned := FALSE;
      bZeroEndOwned := FALSE;
      bStoppedLatched := FALSE;
  END_IF;

  // 到位和终速到达可先置位，定位块释放 Busy 后才确认本次自然完成。
  bNaturalComplete := bAxisOK AND (iAxisState = cAxisFinished) AND bPositionOwned AND bZeroEndOwned
      AND bPositionTicketCurrent AND NOT bStoppedLatched AND bMoveCompleteReceipt
      AND ((iStep <> 200) OR (bStopForPosition AND (udiPositionStopID = 0)));
  IF bNaturalComplete THEN
      bStoppedLatched := TRUE;
  END_IF;
  bIdleStopAck := bIdleStopAck AND (iStep = 10) AND bAxisOK
      AND (iAxisState = cAxisIdle) AND (fbHYD_ReadStatus.COMMANDID = 0);
  bSegmentStopped := bIdleStopAck OR (bStoppedLatched AND bAxisOK AND bSegmentTicketCurrent
      AND (iAxisState = cAxisFinished) AND NOT bRestartPending AND ((iStep = 10) OR (iStep = 100)));

  IF iStep = 10 THEN
      bBusy := FALSE;
      bDone := FALSE;
  ELSIF iStep = 100 OR iStep = 105 THEN
      bBusy := TRUE;
      IF uiActiveMode = 1 THEN
          bDone := fbMoveContAbs.InEndVelocity;
          bPositionReached := fbMoveContAbs.PositionReached;
      ELSIF uiActiveMode = 2 THEN
          bDone := fbMoveVel.InVelocity;
          bPositionReached := FALSE;
      ELSIF uiActiveMode = 3 THEN
          bDone := fbPresHdl.INPRESSURE;
          bPositionReached := FALSE;
      ELSE
          bDone := FALSE;
          bPositionReached := FALSE;
      END_IF;
      bInVelocity := fbMoveVel.InVelocity;
      bInPressure := fbPresHdl.INPRESSURE;
  ELSIF iStep = 200 THEN
      bBusy := TRUE; bDone := FALSE; bPositionReached := FALSE;
  ELSIF iStep = 300 THEN
      bBusy := TRUE; bDone := FALSE; bPositionReached := FALSE;
  ELSIF iStep = 400 THEN
      bBusy := TRUE; bDone := FALSE; bPositionReached := FALSE;
  ELSE
      bBusy := FALSE; bDone := FALSE; bPositionReached := FALSE;
  END_IF;

  bStandStillOrAllowUpdate := NOT bBusy OR ( iStep = 100 OR iStep = 105 );
  uiPrevSentMode := uiSentMode;
END_FUNCTION_BLOCK
