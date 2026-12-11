#ifndef HYD_MOTION_INTERFACE_H
#define HYD_MOTION_INTERFACE_H

#include "motion_control.h"
#include "debug_values.h"
#include "accessor.h"
#include "iec_types_all.h"
 
/********** 运动控制功能块指令 公共接口函数 **********/
/* 外部代码（例如PLC逻辑）可调用本系列函数，实现与运动控制功能块的交互。
   函数在指令处理流程中完成必要的合法性校验、状态更新与诊断信息上报。
   运动控制逻辑的实际运算执行在Cycle()/Scan()循环函数中实现，需在主控循环中周期性调用。 */
/* 指令处理约束规范：
1. 每个函数都会结合功能块当前运行状态对指令进行校验，返回布尔值，标识指令请求是否合法成功。
2. 校验通过时，指令将进入队列，等待下一次Cycle()/Scan()周期执行；同时立即完成所需的状态更新与诊断上报。
3. 校验失败时，函数返回false，并可写入诊断错误码，说明指令拒绝原因（如：状态非法、配方缺失、运动段未完成等）。
4. 本类函数不会直接操作激活(ACTIVE)、忙碌(BUSY)输出信号；
   该类输出由内部状态机在Cycle()/Scan()周期内，根据待执行指令与当前运行上下文统一管理。
5. 备注：本接口函数的具体实现位于 motion_control.c 文件；
   设计用于可访问 HYD_MotionControlFB 实例的外部代码调用（如通过API分层接口、嵌入式场景直接调用）。 */





/*
 * IEC pressure-unit contract:
 * PLC-facing pressure values use bar; pressure target transition time uses ms:
 *   HYD_AXISMOTION.SETPRESSURE / ACTPRESSURE / PRESSURERAMPRATE,
 *   HYD_MOVECONTINUOUSABSOLUTE.PRESSURELIMIT,
 *   HYD_MOVEVELOCITY.PRESSURELIMIT,
 *   HYD_PRESSUREHANDLE.PRESSURE / PRESSURERAMPRATE (ms). PressureHandle's
 *   FLOWLIMITPERCENT scales the pressure mode forward flow cap.
 *   HYD_SETAXISFEEDBACK.ACT_PRESSURE,
 *   HYD_READSIMFEEDBACK.PRESSURE.
 * The IEC adapter passes pressure values in bar and ramp time in ms; the
 * pressure closed-loop path consumes the same bar domain.
 */

/*
 * HYD_AXISMOTION ownership contract (Sprint 0 spec C-1):
 *
 * The structure is a bidirectional shared buffer between the PLC process
 * layer and the HydroMotionLib runtime. Field ownership is partitioned
 * into two halves; runtime and PLC each touch only their own half.
 *
 * Setpoint half -- PLC -> runtime, runtime MUST NOT write back:
 *   SEGMENTTAG, SEGMENTTYPE, PLANNER, MODE, ENDCONDITION, DIRECTION,
 *   SETPOSITION, SETVELOCITY, SETFLOW, SETPRESSURE, ACCELERATION,
 *   DECELERATION, DURATION, PRESSURERAMPRATE.
 *
 * The runtime reads these fields once on the EXECUTE rising edge of a
 * MoveProfile FB (via buildSegmentFromMotion) to build the active segment
 * descriptor. After that, the segment lives in fb->_activeSegment and the
 * runtime does not look at MOTION setpoint fields again until the next
 * rising edge. This guarantees that staging the next segment's setpoint
 * via MOTION between scans is safe even when several FB instances bind
 * to the same physical HYD_AXISMOTION.
 *
 * Actual half -- runtime -> PLC, PLC MUST NOT write back:
 *   ACTPOSITION, ACTVELOCITY, ACTFLOW, ACTPRESSURE, TIMESTAMP.
 *
 * In simulation deployments the runtime publishes ACT* + TIMESTAMP from
 * fb->AXIS_REF every cycle. In non-simulation deployments the PLC writes
 * ACT* + TIMESTAMP from sensor I/O before invoking any FB, and the
 * runtime treats them as input.
 *
 * Multi-FB safety: PLC programs are responsible for ensuring at most
 * one FB writes Setpoint values per scan when several FB instances are
 * pointed at the same axis. The runtime guarantees that its own pass
 * will not contribute to data races on Setpoint fields.
 *
 * See docs/integration/plc-process-layer-integration-guide.md
 * "HYD_AXISMOTION Half-Region Ownership" for the full contract.
 */
__DECLARE_STRUCT_TYPE(HYD_AXISMOTION,
    USINT SEGMENTTAG;
    USINT SEGMENTTYPE;
    USINT PLANNER;
    USINT MODE;
    USINT ENDCONDITION;
    USINT DIRECTION;
    REAL SETPOSITION;
    REAL SETVELOCITY;
    REAL SETFLOW;
    REAL SETPRESSURE;
    /* Transition times in milliseconds, zero defaults to 100 milliseconds. */
    REAL ACCELERATION;
    REAL DECELERATION;
    REAL DURATION;
    /* Pressure target transition time in milliseconds, zero defaults to 20 milliseconds. */
    REAL PRESSURERAMPRATE;
    REAL ACTPOSITION;
    REAL ACTVELOCITY;
    REAL ACTFLOW;
    REAL ACTPRESSURE;
    REAL TIMESTAMP;
  )

// FUNCTION_BLOCK HYD_MOVEPROFILE
// Recipe模式：配方驱动的多段运动控制
// MOTION字段为双向通道，但两半区单向语义 (见 HYD_AXISMOTION 上方契约):
//   Setpoint半区 (PLC -> runtime, runtime 不回写):
//     SET*, SEGMENT*, MODE, ENDCONDITION, DIRECTION, PLANNER,
//     ACCELERATION, DECELERATION, DURATION, PRESSURERAMPRATE
//     runtime 仅在 EXECUTE 上升沿读取一次以构建当前段。
//   Actual半区 (runtime/sensor -> PLC, PLC 不回写): ACT*, TIMESTAMP
// 配方来源:
//   1. 从MOTION字段构建1段配方(EXECUTE时自动加载)
//   2. 外部通过HDY_MotionControlFB_LoadRecipe()预加载多段配方
// Data part
typedef struct {
  // FB Interface - IN, OUT, IN_OUT variables
  __DECLARE_VAR(BOOL,EN)
  __DECLARE_VAR(BOOL,ENO)
  __DECLARE_VAR(SINT,AXISID)
  __DECLARE_VAR(BOOL,EXECUTE)
  __DECLARE_VAR(HYD_AXISMOTION,MOTION)
  __DECLARE_VAR(INT,BUFFERMODE)
  __DECLARE_VAR(BOOL,DONE)
  __DECLARE_VAR(BOOL,BUSY)
  __DECLARE_VAR(BOOL,ACTIVE)
  __DECLARE_VAR(BOOL,COMMANDABORTED)
  __DECLARE_VAR(BOOL,ERROR)
  __DECLARE_VAR(WORD,ERRORID)

  // FB private variables - TEMP, private and located variables
  __DECLARE_VAR(BOOL,EXECUTE0)
  __DECLARE_VAR(BOOL,DONE0)
  __DECLARE_VAR(BOOL,ACTIVE0)
  __DECLARE_VAR(BOOL,_PENDING)
  __DECLARE_VAR(WORD,_EXEC_ID)

} HYD_MOVEPROFILE;

// FUNCTION_BLOCK HYD_LOADPROFILE
// Data part
typedef struct {
  // FB Interface - IN, OUT, IN_OUT variables
  __DECLARE_VAR(BOOL,EN)
  __DECLARE_VAR(BOOL,ENO)
  __DECLARE_VAR(SINT,AXISID)
  __DECLARE_VAR(BOOL,EXECUTE)
  __DECLARE_VAR(HYD_AXISMOTION,MOTION)
  __DECLARE_VAR(BOOL,DONE)
  __DECLARE_VAR(BOOL,BUSY)
  __DECLARE_VAR(BOOL,ERROR)
  __DECLARE_VAR(WORD,ERRORID)

  // FB private variables - TEMP, private and located variables
  __DECLARE_VAR(BOOL,EXECUTE0)
  __DECLARE_VAR(BOOL,DONE0)

} HYD_LOADPROFILE;

// FUNCTION_BLOCK HYD_STOP
// Data part
typedef struct {
  // FB Interface - IN, OUT, IN_OUT variables
  __DECLARE_VAR(BOOL,EN)
  __DECLARE_VAR(BOOL,ENO)
  __DECLARE_VAR(SINT,AXISID)
  __DECLARE_VAR(BOOL,EXECUTE)
  __DECLARE_VAR(REAL,DECELERATION)
  /* Zero stops the selected axis. A nonzero ID must match after the internal scan. */
  __DECLARE_VAR(UDINT,EXPECTEDCOMMANDID)
  __DECLARE_VAR(BOOL,DONE)
  __DECLARE_VAR(BOOL,BUSY)
  __DECLARE_VAR(BOOL,COMMANDABORTED)
  __DECLARE_VAR(BOOL,ERROR)
  __DECLARE_VAR(WORD,ERRORID)
  __DECLARE_VAR(UDINT,COMMANDID)

  // FB private variables - TEMP, private and located variables
  __DECLARE_VAR(BOOL,EXECUTE0)
  __DECLARE_VAR(BOOL,DONE0)
  __DECLARE_VAR(BOOL,ACTIVE0)
  __DECLARE_VAR(BOOL,_PENDING)

} HYD_STOP;

// FUNCTION_BLOCK HYD_Hold
// Data part
typedef struct {
  // FB Interface - IN, OUT, IN_OUT variables
  __DECLARE_VAR(BOOL,EN)
  __DECLARE_VAR(BOOL,ENO)
  __DECLARE_VAR(SINT,AXISID)
  __DECLARE_VAR(BOOL,EXECUTE)
  __DECLARE_VAR(BOOL,DONE)
  __DECLARE_VAR(BOOL,BUSY)
  __DECLARE_VAR(BOOL,ERROR)
  __DECLARE_VAR(WORD,ERRORID)

  // FB private variables - TEMP, private and located variables
  __DECLARE_VAR(BOOL,EXECUTE0)
  __DECLARE_VAR(BOOL,DONE0)
  __DECLARE_VAR(BOOL,_PENDING)

} HYD_HOLD;

// FUNCTION_BLOCK HYD_Resume
// Data part
typedef struct {
  // FB Interface - IN, OUT, IN_OUT variables
  __DECLARE_VAR(BOOL,EN)
  __DECLARE_VAR(BOOL,ENO)
  __DECLARE_VAR(SINT,AXISID)
  __DECLARE_VAR(BOOL,EXECUTE)
  __DECLARE_VAR(BOOL,DONE)
  __DECLARE_VAR(BOOL,BUSY)
  __DECLARE_VAR(BOOL,ERROR)
  __DECLARE_VAR(WORD,ERRORID)

  // FB private variables - TEMP, private and located variables
  __DECLARE_VAR(BOOL,EXECUTE0)
  __DECLARE_VAR(BOOL,DONE0)
  __DECLARE_VAR(BOOL,_PENDING)

} HYD_RESUME;

// FUNCTION_BLOCK HYD_MoveAbsolute
// Note: JERK and CONTINUOUSUPDATE are currently reserved compatibility pins.
// Non-default values are rejected by the IEC adapter until runtime support exists.
// ACCELERATION and DECELERATION are transition times in milliseconds.
// POSITIONREACHED reports final position tolerance independently of DONE.
// Data part
typedef struct {
  // FB Interface - IN, OUT, IN_OUT variables
  __DECLARE_VAR(BOOL,EN)
  __DECLARE_VAR(BOOL,ENO)
  __DECLARE_VAR(SINT,AXISID)
  __DECLARE_VAR(BOOL,EXECUTE)
  __DECLARE_VAR(BOOL,CONTINUOUSUPDATE)
  __DECLARE_VAR(REAL,POSITION)
  __DECLARE_VAR(REAL,VELOCITY)
  /* Acceleration/deceleration transition times in milliseconds (minimum 100 milliseconds). */
  __DECLARE_VAR(REAL,ACCELERATION)
  __DECLARE_VAR(REAL,DECELERATION)
  __DECLARE_VAR(REAL,JERK)
  __DECLARE_VAR(SINT,DIRECTION)
  __DECLARE_VAR(INT,BUFFERMODE)
  __DECLARE_VAR(BOOL,DONE)
  __DECLARE_VAR(BOOL,POSITIONREACHED)
  __DECLARE_VAR(BOOL,BUSY)
  __DECLARE_VAR(BOOL,ACTIVE)
  __DECLARE_VAR(BOOL,COMMANDABORTED)
  __DECLARE_VAR(BOOL,ERROR)
  __DECLARE_VAR(WORD,ERRORID)

  // FB private variables - TEMP, private and located variables
  __DECLARE_VAR(BOOL,EXECUTE0)
  __DECLARE_VAR(BOOL,DONE0)
  __DECLARE_VAR(BOOL,POSITIONREACHED0)
  __DECLARE_VAR(BOOL,ACTIVE0)
  __DECLARE_VAR(BOOL,_PENDING)
  __DECLARE_VAR(WORD,_EXEC_ID)

} HYD_MOVEABSOLUTE;

// FUNCTION_BLOCK HYD_MoveContinuousAbsolute
typedef struct {
  __DECLARE_VAR(BOOL,EN)
  __DECLARE_VAR(BOOL,ENO)
  __DECLARE_VAR(SINT,AXISID)
  __DECLARE_VAR(BOOL,EXECUTE)
  __DECLARE_VAR(REAL,POSITION)
  __DECLARE_VAR(REAL,VELOCITY)
  __DECLARE_VAR(REAL,ENDVELOCITY)
  __DECLARE_VAR(SINT,ENDVELOCITYDIRECTION)
  /* Acceleration/deceleration transition times in milliseconds (minimum 100 milliseconds). */
  __DECLARE_VAR(REAL,ACCELERATION)
  __DECLARE_VAR(REAL,DECELERATION)
  __DECLARE_VAR(REAL,JERK)
  __DECLARE_VAR(SINT,DIRECTION)
  __DECLARE_VAR(BOOL,ADAPTENDVELTOAVOIDOVERSHOOT)
  __DECLARE_VAR(REAL,PRESSURELIMIT)
  /* 泵流量百分比（%）：0 = 关闭；(0,100] = 巡航按泵流量上限的百分比，VELOCITY 仅作安全上限。 */
  __DECLARE_VAR(REAL,PUMPFLOWPERCENT)
  __DECLARE_VAR(BOOL,INENDVELOCITY)
  __DECLARE_VAR(BOOL,POSITIONREACHED)
  __DECLARE_VAR(BOOL,BUSY)
  __DECLARE_VAR(BOOL,COMMANDABORTED)
  __DECLARE_VAR(BOOL,ERROR)
  __DECLARE_VAR(WORD,ERRORID)
  __DECLARE_VAR(UDINT,COMMANDID)

  __DECLARE_VAR(BOOL,EXECUTE0)
  __DECLARE_VAR(BOOL,INENDVELOCITY0)
  __DECLARE_VAR(BOOL,POSITIONREACHED0)
  __DECLARE_VAR(BOOL,_PENDING)
  __DECLARE_VAR(WORD,_EXEC_ID)
} HYD_MOVECONTINUOUSABSOLUTE;


// FUNCTION_BLOCK HYD_MoveVelocity
// PRESSURELIMIT is a HYD hydraulic extension to the PLCopen-style interface.
// It uses bar; positive values set the command limit, while nonpositive values
// use the axis-level HYD_MotionControlFB.PRESSURE_LIMIT default.
// CONTINUOUSUPDATE also updates PRESSURELIMIT while this FB owns the active segment.
// JERK remains reserved and nonzero values are rejected by the IEC adapter.
// Data part
typedef struct {
  // FB Interface - IN, OUT, IN_OUT variables
  __DECLARE_VAR(BOOL,EN)
  __DECLARE_VAR(BOOL,ENO)
  __DECLARE_VAR(SINT,AXISID)
  __DECLARE_VAR(BOOL,EXECUTE)
  __DECLARE_VAR(BOOL,CONTINUOUSUPDATE)
  __DECLARE_VAR(REAL,VELOCITY)
  /* Acceleration/deceleration transition times in milliseconds (minimum 100 milliseconds). */
  __DECLARE_VAR(REAL,ACCELERATION)
  __DECLARE_VAR(REAL,DECELERATION)
  __DECLARE_VAR(REAL,JERK)
  __DECLARE_VAR(SINT,DIRECTION)
  __DECLARE_VAR(INT,BUFFERMODE)
  __DECLARE_VAR(REAL,PRESSURELIMIT)
  __DECLARE_VAR(BOOL,INVELOCITY)
  __DECLARE_VAR(BOOL,BUSY)
  __DECLARE_VAR(BOOL,ACTIVE)
  __DECLARE_VAR(BOOL,COMMANDABORTED)
  __DECLARE_VAR(BOOL,ERROR)
  __DECLARE_VAR(WORD,ERRORID)

  // FB private variables - TEMP, private and located variables
  __DECLARE_VAR(BOOL,EXECUTE0)
  __DECLARE_VAR(BOOL,INVELOCITY0)
  __DECLARE_VAR(BOOL,ACTIVE0)
  __DECLARE_VAR(BOOL,_PENDING)
  __DECLARE_VAR(WORD,_EXEC_ID)

} HYD_MOVEVELOCITY;

// FUNCTION_BLOCK HYD_Reset
// Data part
typedef struct {
  // FB Interface - IN, OUT, IN_OUT variables
  __DECLARE_VAR(BOOL,EN)
  __DECLARE_VAR(BOOL,ENO)
  __DECLARE_VAR(SINT,AXISID)
  __DECLARE_VAR(BOOL,EXECUTE)
  __DECLARE_VAR(BOOL,DONE)
  __DECLARE_VAR(BOOL,BUSY)
  __DECLARE_VAR(BOOL,ERROR)
  __DECLARE_VAR(WORD,ERRORID)

  // FB private variables - TEMP, private and located variables
  __DECLARE_VAR(BOOL,EXECUTE0)
  __DECLARE_VAR(BOOL,DONE0)

} HYD_RESET;

// FUNCTION_BLOCK HYD_PressureHandle
// Data part
typedef struct {
  // FB Interface - IN, OUT, IN_OUT variables
  __DECLARE_VAR(BOOL,EN)
  __DECLARE_VAR(BOOL,ENO)
  __DECLARE_VAR(SINT,AXISID)
  __DECLARE_VAR(BOOL,EXECUTE)
  __DECLARE_VAR(BOOL,CONTINUOUSUPDATE)
  __DECLARE_VAR(REAL,PRESSURE)
  /* Pressure target transition time in milliseconds, zero defaults to 20 milliseconds. */
  __DECLARE_VAR(REAL,PRESSURERAMPRATE)
  __DECLARE_VAR(REAL,DURATION)
  /* Percentage of the pressure mode forward flow cap, in (0,100]. IEC initial
   * value 100 uses the whole mode cap. Native C callers set it explicitly. */
  __DECLARE_VAR(REAL,FLOWLIMITPERCENT)
  __DECLARE_VAR(INT,BUFFERMODE)
  __DECLARE_VAR(BOOL,INPRESSURE)
  __DECLARE_VAR(BOOL,DONE)
  __DECLARE_VAR(BOOL,BUSY)
  __DECLARE_VAR(BOOL,ACTIVE)
  __DECLARE_VAR(BOOL,COMMANDABORTED)
  __DECLARE_VAR(BOOL,ERROR)
  __DECLARE_VAR(WORD,ERRORID)

  // FB private variables - TEMP, private and located variables
  __DECLARE_VAR(BOOL,EXECUTE0)
  __DECLARE_VAR(BOOL,INPRESSURE0)
  __DECLARE_VAR(BOOL,ACTIVE0)
  __DECLARE_VAR(BOOL,_PENDING)
  __DECLARE_VAR(WORD,_EXEC_ID)

} HYD_PRESSUREHANDLE;

// FUNCTION_BLOCK HYD_CREATEMOTION
// Data part
typedef struct {
  // FB Interface - IN, OUT, IN_OUT variables
  __DECLARE_VAR(BOOL,EN)
  __DECLARE_VAR(BOOL,ENO)
  __DECLARE_VAR(BOOL,USE_RECIPE)
  /* Pump gain [rpm/(L/min)] and speed limit [rpm]. IEC initial values: 20/1800.
   * Native C 0/0 uses those library defaults. Positive gain with zero speed
   * limit disables output. Complete valid physical calibration takes precedence. */
  __DECLARE_VAR(REAL,FLOW_TO_PUMPSPEED)
  __DECLARE_VAR(REAL,PUMPSPEED_LIMIT)
  __DECLARE_VAR(BOOL,USE_SIMULATION)
  __DECLARE_VAR(SINT,MECHANISM_TYPE)
  __DECLARE_VAR(SINT,AXISID)
  __DECLARE_VAR(BOOL,DONE)
  __DECLARE_VAR(BOOL,BUSY)
  __DECLARE_VAR(BOOL,ERROR)
  __DECLARE_VAR(WORD,ERRORID)

  // FB private variables - TEMP, private and located variables
  __DECLARE_VAR(BOOL,DONE0)
  __DECLARE_VAR(SINT,_RESERVED_AXIS)
  __DECLARE_VAR(USINT,_RESERVED_SLOT)
  __DECLARE_VAR(USINT,_VALIDATION_TOKEN)
  __DECLARE_VAR(BOOL,_CREATE_ACTIVE)
  __DECLARE_VAR(WORD,_FRAMEWORK_GENERATION)

} HYD_CREATEMOTION;

// FUNCTION_BLOCK HYD_CONFIGURETOGGLEMECHANISM
// Data part
typedef struct {
  // FB Interface - IN, OUT, IN_OUT variables
  __DECLARE_VAR(BOOL,EN)
  __DECLARE_VAR(BOOL,ENO)
  __DECLARE_VAR(SINT,AXISID)
  __DECLARE_VAR(BOOL,EXECUTE)
  __DECLARE_VAR(LREAL,LR)
  __DECLARE_VAR(LREAL,LF)
  __DECLARE_VAR(LREAL,LPF)
  __DECLARE_VAR(LREAL,LPK)
  __DECLARE_VAR(LREAL,LD)
  __DECLARE_VAR(LREAL,HF)
  __DECLARE_VAR(LREAL,HM)
  __DECLARE_VAR(LREAL,DC)
  __DECLARE_VAR(LREAL,SM)
  __DECLARE_VAR(LREAL,XHANDOFF)
  __DECLARE_VAR(SINT,SIGMA_K)
  __DECLARE_VAR(SINT,SIGN_B)
  __DECLARE_VAR(SINT,TAU_S)
  __DECLARE_VAR(SINT,SIGMA_C)
  __DECLARE_VAR(BOOL,DONE)
  __DECLARE_VAR(BOOL,BUSY)
  __DECLARE_VAR(BOOL,ERROR)
  __DECLARE_VAR(WORD,ERRORID)
  __DECLARE_VAR(WORD,CONFIG_VERSION)

  // FB private variables - TEMP, private and located variables
  __DECLARE_VAR(BOOL,EXECUTE0)
  __DECLARE_VAR(USINT,VALIDATION_TOKEN)
  __DECLARE_VAR(BOOL,ACTIVE)
  __DECLARE_VAR(SINT,CONFIG_AXIS)
  __DECLARE_VAR(WORD,_FRAMEWORK_GENERATION)

} HYD_CONFIGURETOGGLEMECHANISM;

// FUNCTION_BLOCK HYD_READTOGGLEMECHANISM
// Data part
typedef struct {
  // FB Interface - IN, OUT, IN_OUT variables
  __DECLARE_VAR(BOOL,EN)
  __DECLARE_VAR(BOOL,ENO)
  __DECLARE_VAR(SINT,AXISID)
  __DECLARE_VAR(BOOL,ENABLE)
  __DECLARE_VAR(BOOL,VALID)
  __DECLARE_VAR(BOOL,USING_DEFAULTS)
  __DECLARE_VAR(LREAL,LR)
  __DECLARE_VAR(LREAL,LF)
  __DECLARE_VAR(LREAL,LPF)
  __DECLARE_VAR(LREAL,LPK)
  __DECLARE_VAR(LREAL,LD)
  __DECLARE_VAR(LREAL,HF)
  __DECLARE_VAR(LREAL,HM)
  __DECLARE_VAR(LREAL,DC)
  __DECLARE_VAR(LREAL,SM)
  __DECLARE_VAR(LREAL,XHANDOFF)
  __DECLARE_VAR(SINT,SIGMA_K)
  __DECLARE_VAR(SINT,SIGN_B)
  __DECLARE_VAR(SINT,TAU_S)
  __DECLARE_VAR(SINT,SIGMA_C)
  __DECLARE_VAR(WORD,CONFIG_VERSION)
  __DECLARE_VAR(LREAL,X_GEOMETRY_MIN)
  __DECLARE_VAR(LREAL,X_HANDOFF_EFFECTIVE)
  __DECLARE_VAR(LREAL,XS_MIN)
  __DECLARE_VAR(LREAL,XS_MAX)
  __DECLARE_VAR(LREAL,K_MIN)
  __DECLARE_VAR(LREAL,K_MAX)
  __DECLARE_VAR(BOOL,ERROR)
  __DECLARE_VAR(WORD,ERRORID)

} HYD_READTOGGLEMECHANISM;

// FUNCTION_BLOCK HYD_READMAXTEMPLATEVELOCITY
// Data part
typedef struct {
  // FB Interface - IN, OUT, IN_OUT variables
  __DECLARE_VAR(BOOL,EN)
  __DECLARE_VAR(BOOL,ENO)
  __DECLARE_VAR(SINT,AXISID)
  __DECLARE_VAR(BOOL,ENABLE)
  /* Template range [mm]; DIRECTION uses PLCopen codes, 0 = sign of XTO-XFROM. */
  __DECLARE_VAR(REAL,XFROM)
  __DECLARE_VAR(REAL,XTO)
  __DECLARE_VAR(SINT,DIRECTION)
  __DECLARE_VAR(BOOL,VALID)
  __DECLARE_VAR(BOOL,ERROR)
  __DECLARE_VAR(WORD,ERRORID)
  /* mm/s template velocity at the flow cap; max |dXs/dXm|; L/min flow cap. */
  __DECLARE_VAR(REAL,MAXVELOCITY)
  __DECLARE_VAR(REAL,VELOCITYRATIOMAX)
  __DECLARE_VAR(REAL,FLOWLIMIT)

} HYD_READMAXTEMPLATEVELOCITY;

// FUNCTION_BLOCK HYD_SETAXISFEEDBACK
// Data part
typedef struct {
  // FB Interface - IN, OUT, IN_OUT variables
  __DECLARE_VAR(BOOL,EN)
  __DECLARE_VAR(BOOL,ENO)
  __DECLARE_VAR(SINT,AXISID)
  __DECLARE_VAR(BOOL,ENABLE)
  __DECLARE_VAR(REAL,ACT_POSITION)
  __DECLARE_VAR(REAL,ACT_VELOCITY)
  __DECLARE_VAR(REAL,ACT_FLOW)
  __DECLARE_VAR(REAL,ACT_PRESSURE)
  __DECLARE_VAR(REAL,TIMESTAMP)
  __DECLARE_VAR(BOOL,DONE)
  __DECLARE_VAR(BOOL,BUSY)
  __DECLARE_VAR(BOOL,ERROR)
  __DECLARE_VAR(WORD,ERRORID)

  // FB private variables - TEMP, private and located variables
  __DECLARE_VAR(BOOL,DONE0)

} HYD_SETAXISFEEDBACK;

/* System-level shared single-pump feedback. This is deliberately separate
 * from HYD_SETAXISFEEDBACK because one pump serves multiple axes. */
typedef struct {
  __DECLARE_VAR(BOOL,EN)
  __DECLARE_VAR(BOOL,ENO)
  __DECLARE_VAR(BOOL,ENABLE)
  __DECLARE_VAR(REAL,PUMP_SPEED_RPM)
  __DECLARE_VAR(REAL,PUMP_ANGLE_DEG)
  __DECLARE_VAR(REAL,PUMP_TORQUE_PCT_TN)
  __DECLARE_VAR(REAL,TIMESTAMP)
  __DECLARE_VAR(BOOL,DONE)
  __DECLARE_VAR(BOOL,BUSY)
  __DECLARE_VAR(BOOL,ERROR)
  __DECLARE_VAR(WORD,ERRORID)
} HYD_SETPUMPFEEDBACK;

// FUNCTION_BLOCK HYD_GETPUMPREQUEST
// Data part
typedef struct {
  // FB Interface - IN, OUT, IN_OUT variables
  __DECLARE_VAR(BOOL,EN)
  __DECLARE_VAR(BOOL,ENO)
  __DECLARE_VAR(BOOL,ENABLE)
  __DECLARE_VAR(SINT,STRATEGY)
  __DECLARE_VAR(BOOL,ALLOW_NEGATIVE)   /* 允许负转速输出（反转卸压），默认 FALSE */
  __DECLARE_VAR(REAL,PUMPSPEED)
  __DECLARE_VAR(BOOL,CONFLICT)
  __DECLARE_VAR(BOOL,BUSY)
  __DECLARE_VAR(BOOL,DONE)
  __DECLARE_VAR(BOOL,ERROR)
  __DECLARE_VAR(WORD,ERRORID)

  // FB private variables - TEMP, private and located variables
  __DECLARE_VAR(BOOL,DONE0)
  __DECLARE_VAR(BOOL,ALLOW_NEGATIVE0)  /* 内部缓存，用于边沿检测（如需） */

} HYD_GETPUMPREQUEST;

// FUNCTION_BLOCK HYD_READSTATUS
// Data part
typedef struct {
  // FB Interface - IN, OUT, IN_OUT variables
  __DECLARE_VAR(BOOL,EN)
  __DECLARE_VAR(BOOL,ENO)
  __DECLARE_VAR(SINT,AXISID)
  __DECLARE_VAR(BOOL,ENABLE)
  __DECLARE_VAR(BOOL,VALID)
  __DECLARE_VAR(BOOL,BUSY)
  __DECLARE_VAR(BOOL,ERROR)
  __DECLARE_VAR(WORD,ERRORID)
  __DECLARE_VAR(UINT,STATE)
  __DECLARE_VAR(INT,PRESSURECONTROLLERAPPLIED)
  __DECLARE_VAR(SINT,MECHANISMTYPE)
  __DECLARE_VAR(SINT,ACTUATORDIRECTION)
  __DECLARE_VAR(REAL,ACTUATORPOSITION)
  __DECLARE_VAR(REAL,ACTUATORVELOCITYCOMMAND)
  __DECLARE_VAR(REAL,VELOCITYRATIO)
  __DECLARE_VAR(WORD,MECHANISMCONFIGVERSION)
  __DECLARE_VAR(REAL,REQUESTEDFLOW)
  /* Pump hardware capacity [L/min] from the last applicable control cycle with
   * HYD_ENABLE_FLOW_DIAGNOSTIC_TELEMETRY enabled. Zero in the default build. */
  __DECLARE_VAR(REAL,MAXFLOW)
  __DECLARE_VAR(REAL,MAXTEMPLATEVELOCITY)
  __DECLARE_VAR(REAL,EFFECTIVECYLINDERGAIN)
  __DECLARE_VAR(BOOL,FLOWLIMITACTIVE)
  __DECLARE_VAR(BOOL,PUMPSPEEDLIMITACTIVE)
  __DECLARE_VAR(BOOL,PRESSURELIMITACTIVE)
  __DECLARE_VAR(BOOL,SOFTLIMITACTIVE)
  __DECLARE_VAR(BOOL,DERATED)
  /* Current runtime references: bar, L/min, and signed mm/s. */
  __DECLARE_VAR(REAL,PRESSUREREFERENCE)
  __DECLARE_VAR(REAL,FLOWREFERENCE)
  __DECLARE_VAR(REAL,VELOCITYREFERENCE)
  __DECLARE_VAR(UDINT,COMMANDID)
  __DECLARE_VAR(INT,COMMANDKIND)

  // FB private variables - TEMP, private and located variables

} HYD_READSTATUS;

// FUNCTION_BLOCK HYD_READERROR
// Data part
typedef struct {
  // FB Interface - IN, OUT, IN_OUT variables
  __DECLARE_VAR(BOOL,EN)
  __DECLARE_VAR(BOOL,ENO)
  __DECLARE_VAR(SINT,AXISID)
  __DECLARE_VAR(BOOL,ENABLE)
  __DECLARE_VAR(BOOL,VALID)
  __DECLARE_VAR(BOOL,BUSY)
  __DECLARE_VAR(BOOL,ERROR)
  __DECLARE_VAR(WORD,ERRORID)

  // FB private variables - TEMP, private and located variables

} HYD_READERROR;

// FUNCTION_BLOCK HYD_READSIMFEEDBACK
// Data part
typedef struct {
  // FB Interface - IN, OUT, IN_OUT variables
  __DECLARE_VAR(BOOL,EN)
  __DECLARE_VAR(BOOL,ENO)
  __DECLARE_VAR(SINT,AXISID)
  __DECLARE_VAR(BOOL,ENABLE)
  __DECLARE_VAR(BOOL,VALID)
  __DECLARE_VAR(BOOL,BUSY)
  __DECLARE_VAR(BOOL,ERROR)
  __DECLARE_VAR(WORD,ERRORID)
  __DECLARE_VAR(REAL,POSITION)
  __DECLARE_VAR(REAL,VELOCITY)
  __DECLARE_VAR(REAL,FLOW)
  __DECLARE_VAR(REAL,PRESSURE)

  // FB private variables - TEMP, private and located variables

} HYD_READSIMFEEDBACK;

// FUNCTION_BLOCK HYD_READDEBUG
// Reads the global eight-channel debug value bank.
typedef struct {
  // FB Interface - IN, OUT, IN_OUT variables
  __DECLARE_VAR(BOOL,EN)
  __DECLARE_VAR(BOOL,ENO)
  __DECLARE_VAR(BOOL,ENABLE)
  __DECLARE_VAR(BOOL,VALID)
  __DECLARE_VAR(BOOL,BUSY)
  __DECLARE_VAR(BOOL,ERROR)
  __DECLARE_VAR(WORD,ERRORID)
  __DECLARE_VAR(REAL,VALUE0)
  __DECLARE_VAR(REAL,VALUE1)
  __DECLARE_VAR(REAL,VALUE2)
  __DECLARE_VAR(REAL,VALUE3)
  __DECLARE_VAR(REAL,VALUE4)
  __DECLARE_VAR(REAL,VALUE5)
  __DECLARE_VAR(REAL,VALUE6)
  __DECLARE_VAR(REAL,VALUE7)

  // FB private variables - TEMP, private and located variables

} HYD_READDEBUG;

// FUNCTION_BLOCK HYD_READPARAMETER
// Data part
typedef struct {
  // FB Interface - IN, OUT, IN_OUT variables
  __DECLARE_VAR(BOOL,EN)
  __DECLARE_VAR(BOOL,ENO)
  __DECLARE_VAR(SINT,AXISID)
  __DECLARE_VAR(BOOL,ENABLE)
  __DECLARE_VAR(INT,PARAMETERNUMBER)
  __DECLARE_VAR(BOOL,VALID)
  __DECLARE_VAR(BOOL,BUSY)
  __DECLARE_VAR(BOOL,ERROR)
  __DECLARE_VAR(WORD,ERRORID)
  __DECLARE_VAR(LREAL,VALUE)

  // FB private variables - TEMP, private and located variables
  __DECLARE_VAR(BOOL,ENABLE0)

} HYD_READPARAMETER;

// FUNCTION_BLOCK HYD_WRITEPARAMETER
// Data part
typedef struct {
  // FB Interface - IN, OUT, IN_OUT variables
  __DECLARE_VAR(BOOL,EN)
  __DECLARE_VAR(BOOL,ENO)
  __DECLARE_VAR(SINT,AXISID)
  __DECLARE_VAR(BOOL,EXECUTE)
  __DECLARE_VAR(INT,PARAMETERNUMBER)
  __DECLARE_VAR(LREAL,VALUE)
  __DECLARE_VAR(BOOL,DONE)
  __DECLARE_VAR(BOOL,BUSY)
  __DECLARE_VAR(BOOL,ERROR)
  __DECLARE_VAR(WORD,ERRORID)

  // FB private variables - TEMP, private and located variables
  __DECLARE_VAR(BOOL,EXECUTE0)
  __DECLARE_VAR(BOOL,DONE0)

} HYD_WRITEPARAMETER;

// FUNCTION_BLOCK HYD_READBOOLPARAMETER
// Data part
typedef struct {
  // FB Interface - IN, OUT, IN_OUT variables
  __DECLARE_VAR(BOOL,EN)
  __DECLARE_VAR(BOOL,ENO)
  __DECLARE_VAR(SINT,AXISID)
  __DECLARE_VAR(BOOL,ENABLE)
  __DECLARE_VAR(INT,PARAMETERNUMBER)
  __DECLARE_VAR(BOOL,VALID)
  __DECLARE_VAR(BOOL,BUSY)
  __DECLARE_VAR(BOOL,ERROR)
  __DECLARE_VAR(WORD,ERRORID)
  __DECLARE_VAR(BOOL,VALUE)

  // FB private variables - TEMP, private and located variables
  __DECLARE_VAR(BOOL,ENABLE0)

} HYD_READBOOLPARAMETER;

// FUNCTION_BLOCK HYD_WRITEBOOLPARAMETER
// Data part
typedef struct {
  // FB Interface - IN, OUT, IN_OUT variables
  __DECLARE_VAR(BOOL,EN)
  __DECLARE_VAR(BOOL,ENO)
  __DECLARE_VAR(SINT,AXISID)
  __DECLARE_VAR(BOOL,EXECUTE)
  __DECLARE_VAR(INT,PARAMETERNUMBER)
  __DECLARE_VAR(BOOL,VALUE)
  __DECLARE_VAR(BOOL,DONE)
  __DECLARE_VAR(BOOL,BUSY)
  __DECLARE_VAR(BOOL,ERROR)
  __DECLARE_VAR(WORD,ERRORID)

  // FB private variables - TEMP, private and located variables
  __DECLARE_VAR(BOOL,EXECUTE0)
  __DECLARE_VAR(BOOL,DONE0)

} HYD_WRITEBOOLPARAMETER;

extern int  __HydMotion_framework_Init();
extern void __HydMotion_framework_Cleanup();
extern void __HydMotion_framework_Retrieve();
extern void __HydMotion_framework_Publish();
extern char* __HydMotion_framework_GetVersion();

extern void __mcl_cmd_CreateMotion(HYD_CREATEMOTION *data__);
extern void __mcl_cmd_ConfigureToggleMechanism(
    HYD_CONFIGURETOGGLEMECHANISM *data__);
extern void __mcl_cmd_ReadToggleMechanism(HYD_READTOGGLEMECHANISM *data__);
extern void __mcl_cmd_ReadMaxTemplateVelocity(HYD_READMAXTEMPLATEVELOCITY *data__);
extern void __mcl_cmd_LoadProfile(HYD_LOADPROFILE *data__);
extern void __mcl_cmd_MoveProfile(HYD_MOVEPROFILE *data__);
/* Recompiled C clients use V2 layouts. The original symbols serve V1 PLC binaries. */
#define __mcl_cmd_Stop __mcl_cmd_Stop_v2
extern void __mcl_cmd_Stop_v2(HYD_STOP *data__);
extern void __mcl_cmd_Hold(HYD_HOLD *data__);
extern void __mcl_cmd_Resume(HYD_RESUME *data__);
extern void __mcl_cmd_MoveAbsolute(HYD_MOVEABSOLUTE *data__);
#define __mcl_cmd_MoveContinuousAbsolute __mcl_cmd_MoveContinuousAbsolute_v2
extern void __mcl_cmd_MoveContinuousAbsolute_v2(HYD_MOVECONTINUOUSABSOLUTE *data__);
extern void __mcl_cmd_Reset(HYD_RESET *data__);
extern void __mcl_cmd_MoveVelocity(HYD_MOVEVELOCITY *data__);
extern void __mcl_cmd_PressureHandle(HYD_PRESSUREHANDLE *data__);
extern void __mcl_cmd_SetAxisFeedback(HYD_SETAXISFEEDBACK *data__);
extern void __mcl_cmd_SetPumpFeedback(HYD_SETPUMPFEEDBACK *data__);
extern void __mcl_cmd_GetPumpRequest(HYD_GETPUMPREQUEST *data__);

#define __mcl_cmd_ReadStatus __mcl_cmd_ReadStatus_v2
extern void __mcl_cmd_ReadStatus_v2(HYD_READSTATUS* data__);
extern void __mcl_cmd_ReadError(HYD_READERROR* data__);
extern void __mcl_cmd_ReadSimFeedback(HYD_READSIMFEEDBACK* data__);
extern void __mcl_cmd_ReadDebug(HYD_READDEBUG* data__);

extern void __mcl_cmd_ReadParameter(HYD_READPARAMETER* data__);
extern void __mcl_cmd_WriteParameter(HYD_WRITEPARAMETER* data__);
extern void __mcl_cmd_ReadBoolParameter(HYD_READBOOLPARAMETER* data__);
extern void __mcl_cmd_WriteBoolParameter(HYD_WRITEBOOLPARAMETER* data__);

#endif
