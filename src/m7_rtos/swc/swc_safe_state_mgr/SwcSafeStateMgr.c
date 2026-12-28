/**
 * =====================================================================================
 * @file        SwcSafeStateMgr.c
 * @brief       AUTOSAR R25-11 SWC: Safe State Manager
 *
 *              Only sender of commands to the actuators. In normal operation it passes on
 *              the command that the arbitrator permits. In the safe state it stops the
 *              vehicle: the steering return and the deceleration start together in the same
 *              10ms cycle. At a speed of SSM_Cal_StopSpeed_mps or below the brake is held.
 *
 *              The safe state begins when
 *                • the arbitrator asks for it, with the flag of its result or with the mode,
 *                • the result of the arbitrator is missing in a cycle,
 *                • the watchdog manager reports a failure: the reset by the hardware watchdog
 *                  takes longer than the FTTI, and until then no command of the driving
 *                  function is passed on,
 *                • a bit of the ports or of the state of this component has flipped.
 *              The last three do not come from the arbitrator. It learns of them from the
 *              port SafeStateStatus and switches the mode in the next cycle.
 *
 *              Steering return
 *              ═══════════════
 *              Returns the steering angle to 0° within SSM_Cal_SteerReturnMaxMs, from the
 *              angle of the last command. No angle is larger than the present envelope.
 *
 *              Cubic Hermite interpolation (smooth-step):
 *                t_norm = cycle_count / total_cycles   ∈ [0, 1]
 *                steer(t) = steer_start * (1 - 3t² + 2t³)
 *
 *              The curve starts and ends with angular velocity zero, so neither the
 *              angle nor the angular velocity makes a step. The largest angular
 *              velocity is 1.5 * steer_start / return time, in the middle.
 *
 *              Deceleration
 *              ════════════
 *              Ramp from SSM_Cal_DecelInitial_mps2 to SSM_Cal_DecelTarget_mps2 in the time
 *              of the steering return.
 *
 * @project     Autonomous Safety-Supervisor Gateway (SEooC)
 * @standards   ISO 26262-6 ASIL D, AUTOSAR R25-11
 * @author      norxs-lab
 * @copyright   (c) 2026 norxs Technology LLC. All rights reserved.
 *              Contact: contact@norxs.com | https://www.norxs.com/
 * @license     SPDX-License-Identifier: LicenseRef-norxs-RI-1.0
 * =====================================================================================
 */

#include "Rte_SafeStateMgr.h"
#include "Dem.h"
#include "SafeData.h"
#include "WdgM.h"

/*=====================================================================================
 * Calibration Parameters
 *====================================================================================*/
#define SAFE_STATE_MGR_START_SEC_CALIB_32
#include "MemMap.h"

/** @brief Max steering return duration [ms] */
static volatile const float32 SSM_Cal_SteerReturnMaxMs    = 500.0f;

/** @brief Minimum deceleration at safe state entry [m/s²] (negative = braking) */
static volatile const float32 SSM_Cal_DecelInitial_mps2   = -2.0f;

/** @brief Deceleration at the end of the ramp [m/s²] */
static volatile const float32 SSM_Cal_DecelTarget_mps2    = -3.5f;

/** @brief Maximum deceleration in safe state [m/s²] */
static volatile const float32 SSM_Cal_DecelMax_mps2       = -8.0f;

/** @brief Speed below which braking hold is applied [m/s] */
static volatile const float32 SSM_Cal_StopSpeed_mps       = 0.5f;

/** @brief Hold brake torque after stop [fraction 0..1] */
static volatile const float32 SSM_Cal_HoldBrakeFraction   = 0.8f;

/** @brief Cycle time [ms] (must match OS task period) */
static volatile const float32 SSM_Cal_CycleTime_ms        = 10.0f;

#define SAFE_STATE_MGR_STOP_SEC_CALIB_32
#include "MemMap.h"

/*=====================================================================================
 * State Machine Definitions
 *====================================================================================*/
#define SSM_PHASE_IDLE              (0U)    /**< Commands of the arbitrator are passed on */
#define SSM_PHASE_RETURN            (1U)    /**< Steering return and deceleration         */
#define SSM_PHASE_HOLD              (2U)    /**< Vehicle stopped, brake held              */

/*=====================================================================================
 * State of the component, stored twice (SafeData.h)
 *  The last angle is a variable of its own. After a flipped bit in the state, the steering
 *  return starts again from this angle.
 *====================================================================================*/
typedef struct
{
    uint32  Phase;
    float32 SteerStart_deg;         /**< Angle at the start of the steering return     */
    float32 ElapsedCycles;          /**< 10ms cycles since the start of the return     */
} SSM_StateType;

#define SAFE_STATE_MGR_START_SEC_VAR_INIT_UNSPECIFIED
#include "MemMap.h"

STATIC_TESTABLE volatile SSM_StateType SSM_State;
STATIC_TESTABLE volatile SSM_StateType SSM_State_Inverse;
STATIC_TESTABLE volatile float32       SSM_LastAngle_deg;
STATIC_TESTABLE volatile float32       SSM_LastAngle_deg_Inverse;

#define SAFE_STATE_MGR_STOP_SEC_VAR_INIT_UNSPECIFIED
#include "MemMap.h"

/*=====================================================================================
 * Internal Helpers
 *====================================================================================*/
#define SAFE_STATE_MGR_START_SEC_CODE
#include "MemMap.h"

static float32 SSM_ClampF32(float32 val, float32 lo, float32 hi)
{
    float32 result;
    if (val < lo)      { result = lo; }
    else if (val > hi) { result = hi; }
    else               { result = val; }
    return result;
}

/*=====================================================================================
 * Internal: Smooth-Step Interpolation (Cubic Hermite)
 *   smoothstep(t) = 3t² - 2t³    for t ∈ [0,1]
 *   steer(t) = steer_start * (1 - smoothstep(t))
 *   Returns steer angle at normalized time t.
 *====================================================================================*/
static float32 SSM_SmoothStepSteer(float32 steerStart_deg, float32 t_norm)
{
    const float32 smoothstep = (3.0f * t_norm * t_norm) - (2.0f * t_norm * t_norm * t_norm);

    return steerStart_deg * (1.0f - smoothstep);
}

/*=====================================================================================
 * Internal: Compute deceleration ramp value at normalized time t ∈ [0,1]
 *   Linear ramp from DecelInitial to DecelTarget over same time as steer return. The
 *   target is limited to the largest deceleration of the safe state.
 *====================================================================================*/
static float32 SSM_ComputeDecelRamp(float32 t_norm)
{
    const float32 target = SSM_ClampF32(SSM_Cal_DecelTarget_mps2, SSM_Cal_DecelMax_mps2, SSM_Cal_DecelInitial_mps2);

    return SSM_Cal_DecelInitial_mps2 + ((target - SSM_Cal_DecelInitial_mps2) * t_norm);
}

/*=====================================================================================
 * Internal: State of the component
 *====================================================================================*/
static void SSM_StoreState(const SSM_StateType * const State, float32 LastAngle_deg)
{
    SafeData_Store((volatile uint8 *)&SSM_State, (volatile uint8 *)&SSM_State_Inverse,
                   (const uint8 *)State, (uint32)sizeof(SSM_StateType));
    SafeData_Store((volatile uint8 *)&SSM_LastAngle_deg, (volatile uint8 *)&SSM_LastAngle_deg_Inverse,
                   (const uint8 *)&LastAngle_deg, (uint32)sizeof(float32));
}

/* Start of the steering return. It takes effect in the present cycle */
static void SSM_StartReturn(SSM_StateType * const State, float32 SteerStart_deg)
{
    State->Phase          = SSM_PHASE_RETURN;
    State->SteerStart_deg = SteerStart_deg;
    State->ElapsedCycles  = 0.0f;
}

/*=====================================================================================
 * Internal: Read the result of the arbitrator
 *  Returns FALSE if it is missing in this cycle or corrupted. The result is then zero, or
 *  the one of an earlier cycle.
 *====================================================================================*/
static boolean SSM_ReadResult(ArbitrationResultType * const Result, boolean * const Corrupted)
{
    const boolean updated = Rte_IsUpdated_ArbitrationResult_Data();
    boolean       usable  = FALSE;

    if (Rte_Read_ArbitrationResult_Data(Result) != RTE_E_OK)
    {
        *Corrupted = TRUE;
    }
    else if (updated == TRUE)
    {
        usable = TRUE;
    }
    else
    {
        /* The arbitrator has not run */
    }

    return usable;
}

/*=====================================================================================
 * Internal: TRUE if the vehicle stands still
 *  A speed without valid sensors does not count: after a reset during the journey it is
 *  zero, although the vehicle moves.
 *====================================================================================*/
static boolean SSM_IsStandstill(boolean * const Corrupted)
{
    VehicleStateType vehicle;
    boolean          standstill = FALSE;

    if (Rte_Read_VehicleState_Data(&vehicle) != RTE_E_OK)
    {
        *Corrupted = TRUE;
    }
    else if ((vehicle.SensorRedundancyOk == TRUE) && (vehicle.VehicleSpeed_mps <= SSM_Cal_StopSpeed_mps))
    {
        standstill = TRUE;
    }
    else
    {
        /* The vehicle moves, or its speed is not known */
    }

    return standstill;
}

/*=====================================================================================
 * Internal: Command of one cycle of the steering return
 *====================================================================================*/
static void SSM_ComputeReturn(const SSM_StateType * const State, ChassisCommandType * const Command)
{
    /* After the return time both curves keep their final value */
    const float32 t_norm = SSM_ClampF32(State->ElapsedCycles / (SSM_Cal_SteerReturnMaxMs / SSM_Cal_CycleTime_ms),
                                        0.0f, 1.0f);

    Command->CommandedSteerAngle_deg    = SSM_SmoothStepSteer(State->SteerStart_deg, t_norm);
    Command->CommandedAcceleration_mps2 = SSM_ComputeDecelRamp(t_norm);
}

/*=====================================================================================
 * SSM_Init: the component starts in the safe state, with the steering at zero
 *====================================================================================*/
void SSM_Init(void)
{
    SSM_StateType state;

    SSM_StartReturn(&state, 0.0f);
    SSM_StoreState(&state, 0.0f);
}

/*=====================================================================================
 * SSM_Run10ms: Main 10ms Cyclic Runnable
 *====================================================================================*/
void SSM_Run10ms(void)
{
    SSM_StateType         state;
    ArbitrationResultType result;
    ChassisCommandType    command;
    SafeStateStatusType   status;
    WdgM_GlobalStatusType watchdog = WDGM_GLOBAL_STATUS_EXPIRED;
    float32               lastAngle_deg;
    boolean               corrupted = FALSE;
    boolean               resultOk;
    boolean               standstill;

    /* --- WDGM Checkpoint: Entry --- */
    (void)WdgM_CheckpointReached(WDGM_SE_SAFE_STATE_MGR, WDGM_CP_SSM_ENTRY);

    /*------------------------------------------------------------------
     * STEP 1: State of the component and inputs
     *------------------------------------------------------------------*/
    resultOk   = SSM_ReadResult(&result, &corrupted);
    standstill = SSM_IsStandstill(&corrupted);
    (void)WdgM_GetGlobalStatus(&watchdog);

    if (SafeData_Load((uint8 *)&state, (volatile uint8 *)&SSM_State, (volatile uint8 *)&SSM_State_Inverse,
                      (uint32)sizeof(state)) == FALSE)
    {
        /* The safe state begins in this cycle, or begins again, from the last angle */
        state.Phase = SSM_PHASE_IDLE;
        corrupted   = TRUE;
    }
    if (SafeData_Load((uint8 *)&lastAngle_deg, (volatile uint8 *)&SSM_LastAngle_deg,
                      (volatile uint8 *)&SSM_LastAngle_deg_Inverse, (uint32)sizeof(float32)) == FALSE)
    {
        /* The result has the angle of the last command, or in normal operation the next one */
        lastAngle_deg = result.CommandedSteerAngle_deg;
        corrupted     = TRUE;
    }

    /* --- WDGM Checkpoint: before the state machine, in every state --- */
    (void)WdgM_CheckpointReached(WDGM_SE_SAFE_STATE_MGR, WDGM_CP_SSM_INTERPOLATION);

    /*------------------------------------------------------------------
     * STEP 2: Command of this cycle
     *------------------------------------------------------------------*/
    if (corrupted == TRUE)
    {
        (void)Dem_SetEventStatus(DEM_EVENT_DATA_CORRUPTED, DEM_EVENT_STATUS_FAILED);
    }

    if ((corrupted == FALSE) && (resultOk == TRUE) && (result.SafeStateActive == FALSE) &&
        (Rte_Mode_SafetyMode_Mode() == RTE_MODE_SafetyMode_NORMAL) && (watchdog == WDGM_GLOBAL_STATUS_OK))
    {
        /* Normal operation: the permitted command */
        state.Phase                        = SSM_PHASE_IDLE;
        command.CommandedSteerAngle_deg    = result.CommandedSteerAngle_deg;
        command.CommandedAcceleration_mps2 = result.CommandedAcceleration_mps2;
        command.SafeStateActive            = FALSE;
        command.ArbitrationCount           = result.ArbitrationCount;
        command.SafetyEnvelopeStatus       = result.SafetyEnvelopeStatus;
    }
    else
    {
        /* Safe state */
        if (state.Phase == SSM_PHASE_IDLE)
        {
            SSM_StartReturn(&state, lastAngle_deg);
            (void)Dem_SetEventStatus(DEM_EVENT_SAFE_STATE_ENTRY, DEM_EVENT_STATUS_FAILED);
        }
        else
        {
            state.ElapsedCycles++;
        }

        if (state.Phase == SSM_PHASE_HOLD)
        {
            command.CommandedSteerAngle_deg    = 0.0f;
            command.CommandedAcceleration_mps2 = SSM_Cal_DecelMax_mps2 * SSM_Cal_HoldBrakeFraction;
        }
        else
        {
            SSM_ComputeReturn(&state, &command);
            if (standstill == TRUE)
            {
                state.Phase = SSM_PHASE_HOLD;       /* From the next cycle on */
                (void)Dem_SetEventStatus(DEM_EVENT_SAFE_STATE_ENTRY, DEM_EVENT_STATUS_PASSED);
            }
        }

        if (resultOk == TRUE)
        {
            command.CommandedSteerAngle_deg = SSM_ClampF32(
                command.CommandedSteerAngle_deg, -result.MaxSteerAngle_deg, result.MaxSteerAngle_deg);
        }
        command.SafeStateActive      = TRUE;
        command.ArbitrationCount     = result.ArbitrationCount;
        command.SafetyEnvelopeStatus = 2U;
    }
    command.Reserved = 0U;

    /*------------------------------------------------------------------
     * STEP 3: Publish the command and the state
     *------------------------------------------------------------------*/
    status.SteerAngle_deg = command.CommandedSteerAngle_deg;
    status.Active         = command.SafeStateActive;
    status.Reserved[0]    = 0U;
    status.Reserved[1]    = 0U;
    status.Reserved[2]    = 0U;
    (void)Rte_Write_ChassisCommand_Data(&command);
    (void)Rte_Write_SafeStateStatus_Data(&status);
    SSM_StoreState(&state, command.CommandedSteerAngle_deg);

    /* --- WDGM Checkpoint: Exit --- */
    (void)WdgM_CheckpointReached(WDGM_SE_SAFE_STATE_MGR, WDGM_CP_SSM_EXIT);
}

#define SAFE_STATE_MGR_STOP_SEC_CODE
#include "MemMap.h"
