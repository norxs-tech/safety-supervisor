/**
 * =====================================================================================
 * @file        SwcSafetyArbitrator.c
 * @brief       AUTOSAR R25-11 SWC: AI Command Plausibility & Safety Envelope Arbitration
 *
 *              Every AI driving command passes through this runnable before it reaches
 *              the actuators of the chassis.
 *
 *              Safety Envelope Algorithm:
 *              ─────────────────────────────────────────────────────────────────────
 *              1. AI Command Plausibility Checks (static bounds)
 *                 • Steer angle request vs. lock angle of the front wheels
 *                 • Acceleration request vs. peak powertrain / braking capability
 *                 • Yaw rate request vs. physical vehicle rollover threshold
 *
 *              2. Dynamic Safety Envelope (physics-based, μ-adaptive)
 *                 The maximum lateral acceleration permissible without loss of control:
 *                   Ay_max = μ * g * SafetyMarginFactor
 *
 *                 From Ackermann geometry, the steer angle that would produce Ay_max:
 *                   steer_max = arctan(Ay_max * Wheelbase / v²)   [rad, then deg]
 *
 *                 A larger request is limited to steer_max in the same cycle. The
 *                 second one in a row → OVERRIDE
 *
 *              3. Yaw Rate Envelope (independent of steer)
 *                 Maximum yaw rate before rollover:
 *                   ψ̇_max = Ay_max / VehicleSpeed
 *                 AI requested yaw rate exceeding this → OVERRIDE
 *
 *              4. Age of the inputs
 *                 The perception computer sends a command in every cycle. One cycle without
 *                 a new command is accepted, because the two computers have different
 *                 clocks. In the second one in a row → OVERRIDE. The state of the vehicle
 *                 has to be new in every cycle.
 *
 *              5. Corrupted Data
 *                 The state of this component and the ports are stored twice (SafeData.h).
 *                 A flipped bit in one of them → OVERRIDE, mode EMERGENCY.
 *
 *              6. Override Action
 *                 • Sets SafeStateActive = TRUE and switches the mode to SAFE_STATE. The
 *                   Safe State Manager SWC follows the flag or the mode
 *                 • Calls Dem_SetEventStatus(DEM_EVENT_SAFETY_ENVELOPE_VIOLATED, FAILED)
 *                 • Writes freeze frame data
 *
 *              The component starts in the safe state. The safe state ends only with a
 *              request of the integrator on the port ReleaseRequest, in a cycle in which the
 *              command and the state of the vehicle are in order (AoU-14).
 *              ─────────────────────────────────────────────────────────────────────
 * @project     Autonomous Safety-Supervisor Gateway (SEooC)
 * @standards   ISO 26262-6 ASIL D, AUTOSAR R25-11, UN R155
 * @author      norxs-lab
 * @copyright   (c) 2026 norxs Technology LLC. All rights reserved.
 *              Contact: contact@norxs.com | https://www.norxs.com/
 * @license     SPDX-License-Identifier: LicenseRef-norxs-RI-1.0
 * =====================================================================================
 */

#include "Rte_SafetyArbitrator.h"
#include "SwcVehicleDynamics.h"   /* VD_WHEELBASE_M */
#include "Dem.h"
#include "Os.h"
#include "SafeData.h"
#include "WdgM.h"

#include <float.h>
#include <math.h>

/*=====================================================================================
 * Calibration Parameters
 *====================================================================================*/
#define SAFETY_ARBITRATOR_START_SEC_CALIB_32
#include "MemMap.h"

/** @brief Gravity constant [m/s²] */
static volatile const float32 SA_Cal_Gravity_mps2         = 9.81f;

/** @brief Safety margin factor applied to μ*g for envelope (0.7 = 30% margin) */
static volatile const float32 SA_Cal_SafetyMarginFactor   = 0.70f;

/** @brief Lock angle of the front wheels [degrees]: 540 deg at the steering wheel, three
 *         turns from lock to lock, with a steering ratio of 15:1. Value of the vehicle */
static volatile const float32 SA_Cal_MaxSteerAngle_deg    = 540.0f / 15.0f;

/** @brief Maximum AI-commanded acceleration [m/s²] (powertrain peak) */
static volatile const float32 SA_Cal_MaxAccel_mps2        = 4.0f;

/** @brief Maximum AI-commanded deceleration [m/s²] (ABS limit) */
static volatile const float32 SA_Cal_MaxDecel_mps2        = 12.0f;

/** @brief Max yaw rate absolute limit regardless of speed [rad/s] */
static volatile const float32 SA_Cal_MaxYawRate_radps     = 1.5f;

/** @brief Min vehicle speed to enable yaw envelope [m/s] */
static volatile const float32 SA_Cal_MinSpeedForYawEnv    = 2.0f;

/** @brief Highest SAE level of the driving function */
static volatile const uint32 SA_Cal_MaxAutonomyLevel      = 4U;

/** @brief Debounce count before confirming envelope violation (×10ms) */
static volatile const uint32 SA_Cal_ViolationDebounce     = 2U;

/** @brief Cycles in a row that the last command is used without a new one (×10ms) */
static volatile const uint32 SA_Cal_CommandMaxAge         = 1U;

/** @brief Time in the safe state after which it is reported (×100ms) */
static volatile const uint32 SA_Cal_SafeStateTimeout      = 100U;

#define SAFETY_ARBITRATOR_STOP_SEC_CALIB_32
#include "MemMap.h"

/** @brief Smallest friction that the envelope assumes, the value of black ice. A fixed
 *         smallest angle would permit more than the tires can hold at high speed: 2 deg at
 *         30 m/s need 11 m/s² of lateral acceleration. */
#define SA_CAL_MIN_MU               (0.10f)

/** @brief Value of a counter that does not count any further */
#define SA_COUNTER_MAX              (0xFFFFU)

/*=====================================================================================
 * State of the component, stored twice (SafeData.h)
 *====================================================================================*/
typedef struct
{
    uint32  Mode;                   /**< Rte_ModeType_SafetyMode                       */
    uint32  DataCorrupted;          /**< TRUE: flipped bit since the last arbitration  */
    uint32  CommandAge;             /**< Cycles since the last new command             */
    uint32  ViolationCount;         /**< Cycles in a row outside of the steering limit */
    uint32  RejectedCommands;       /**< Since the last run of the 100ms runnable      */
    uint32  SafeStateTime_100ms;
    float32 MaxSteerAngle_deg;      /**< Limit of the last cycle with a valid envelope */
} SA_StateType;

#define SAFETY_ARBITRATOR_START_SEC_VAR_INIT_UNSPECIFIED
#include "MemMap.h"

STATIC_TESTABLE volatile SA_StateType SA_State;
STATIC_TESTABLE volatile SA_StateType SA_State_Inverse;

#define SAFETY_ARBITRATOR_STOP_SEC_VAR_INIT_UNSPECIFIED
#include "MemMap.h"

/*=====================================================================================
 * Internal Helpers
 *====================================================================================*/
#define SAFETY_ARBITRATOR_START_SEC_CODE
#include "MemMap.h"

static float32 SA_AbsF32(float32 val)
{
    return (val < 0.0f) ? (-val) : (val);
}

/** @brief FALSE for NaN and infinity. A NaN compares false with every limit, so each
 *         limit check below would accept it. */
static boolean SA_IsFiniteF32(float32 val)
{
    return ((val >= -FLT_MAX) && (val <= FLT_MAX)) ? TRUE : FALSE;
}

/** @brief Lateral acceleration that the envelope permits [m/s²] */
static float32 SA_MaxLateralAccel_mps2(float32 mu)
{
    const float32 muUsed = (mu < SA_CAL_MIN_MU) ? SA_CAL_MIN_MU : mu;

    return muUsed * SA_Cal_Gravity_mps2 * SA_Cal_SafetyMarginFactor;
}

static uint32 SA_IncSat(uint32 count)
{
    return (count < SA_COUNTER_MAX) ? (count + 1U) : count;
}

static float32 SA_ClampF32(float32 val, float32 lo, float32 hi)
{
    float32 result;
    if (val < lo)      { result = lo; }
    else if (val > hi) { result = hi; }
    else               { result = val; }
    return result;
}

/*=====================================================================================
 * Internal: Compute dynamic steer angle limit from μ and vehicle speed
 *  Ackermann: steer_max = atan(Ay_max * L / v²), converted to degrees. Angle of the front
 *  wheels, as in the command (AoU-13).
 *  At standstill atan2f() gives 90 deg without a division by zero. Below walking speed the
 *  lock angle is the smaller limit, so parking maneuvers are not restricted.
 *====================================================================================*/
static float32 SA_ComputeMaxSteerAngle_deg(
    float32 mu,
    float32 speed_mps,
    float32 wheelbase_m)
{
    const float32 steerMax_rad = atan2f(SA_MaxLateralAccel_mps2(mu) * wheelbase_m,
                                        speed_mps * speed_mps);

    return steerMax_rad * (180.0f / 3.14159265f);
}

/*=====================================================================================
 * Internal: Compute maximum yaw rate from Ay_max and speed
 *====================================================================================*/
static float32 SA_ComputeMaxYawRate_radps(float32 mu, float32 speed_mps)
{
    float32 ayMax;
    float32 yawRateMax;

    ayMax = SA_MaxLateralAccel_mps2(mu);

    if (speed_mps < SA_Cal_MinSpeedForYawEnv)
    {
        yawRateMax = SA_Cal_MaxYawRate_radps;
    }
    else
    {
        yawRateMax = ayMax / speed_mps;
        yawRateMax = SA_ClampF32(yawRateMax, 0.0f, SA_Cal_MaxYawRate_radps);
    }

    return yawRateMax;
}

/*=====================================================================================
 * Internal: State of the component
 *====================================================================================*/
static void SA_StoreState(const SA_StateType * const State)
{
    SafeData_Store((volatile uint8 *)&SA_State, (volatile uint8 *)&SA_State_Inverse,
                   (const uint8 *)State, (uint32)sizeof(SA_StateType));
}

/* State at the start and after a flipped bit. No command counts until a new one comes */
static void SA_ResetState(SA_StateType * const State, Rte_ModeType_SafetyMode Mode)
{
    State->Mode                = Mode;
    State->DataCorrupted       = FALSE;
    State->CommandAge          = SA_COUNTER_MAX;
    State->ViolationCount      = 0U;
    State->RejectedCommands    = 0U;
    State->SafeStateTime_100ms = 0U;
    State->MaxSteerAngle_deg   = SA_Cal_MaxSteerAngle_deg;
}

/* The mode never falls from EMERGENCY to SAFE_STATE; only a release leads to NORMAL */
static void SA_RaiseMode(SA_StateType * const State, Rte_ModeType_SafetyMode Mode)
{
    if (State->Mode < Mode)
    {
        State->Mode = Mode;
    }
}

static void SA_ReportCorruptedData(SA_StateType * const State)
{
    State->DataCorrupted = TRUE;
    SA_RaiseMode(State, RTE_MODE_SafetyMode_EMERGENCY);
    (void)Dem_SetEventStatus(DEM_EVENT_DATA_CORRUPTED, DEM_EVENT_STATUS_FAILED);
}

static void SA_LoadState(SA_StateType * const State)
{
    if (SafeData_Load((uint8 *)State, (volatile uint8 *)&SA_State, (volatile uint8 *)&SA_State_Inverse,
                      (uint32)sizeof(*State)) == FALSE)
    {
        SA_ResetState(State, RTE_MODE_SafetyMode_NORMAL);
        SA_ReportCorruptedData(State);
    }
}

/*=====================================================================================
 * Internal: Read the state of the vehicle and update the steering limit
 *  Returns FALSE if the state cannot be used: not written in this cycle, corrupted, sensors
 *  not consistent, or speed or friction not a finite number. The limit of the last cycle
 *  stays then, for the return of the steering in the safe state.
 *====================================================================================*/
static boolean SA_ReadVehicleState(SA_StateType * const State, VehicleStateType * const Vehicle)
{
    const boolean updated = Rte_IsUpdated_VehicleState_Data();
    boolean       usable  = FALSE;

    if (Rte_Read_VehicleState_Data(Vehicle) != RTE_E_OK)
    {
        SA_ReportCorruptedData(State);
    }
    else if ((updated == TRUE) && (Vehicle->SensorRedundancyOk == TRUE) &&
             (SA_IsFiniteF32(Vehicle->VehicleSpeed_mps) == TRUE) &&
             (SA_IsFiniteF32(Vehicle->RoadMuEstimate) == TRUE))
    {
        State->MaxSteerAngle_deg = SA_ClampF32(
            SA_ComputeMaxSteerAngle_deg(Vehicle->RoadMuEstimate, Vehicle->VehicleSpeed_mps, VD_WHEELBASE_M),
            0.0f, SA_Cal_MaxSteerAngle_deg);
        usable = TRUE;
    }
    else
    {
        /* Not usable */
    }

    return usable;
}

/*=====================================================================================
 * Internal: Read the command of the perception computer
 *  Returns FALSE if it is too old or corrupted.
 *====================================================================================*/
static boolean SA_ReadCommand(SA_StateType * const State, AiCommandType * const Command)
{
    boolean usable = FALSE;

    if (Rte_IsUpdated_AiCommand_Data() == TRUE)
    {
        State->CommandAge = 0U;
    }
    else
    {
        State->CommandAge = SA_IncSat(State->CommandAge);
    }

    if (Rte_Read_AiCommand_Data(Command) != RTE_E_OK)
    {
        SA_ReportCorruptedData(State);
    }
    else if (State->CommandAge > SA_Cal_CommandMaxAge)
    {
        (void)Dem_SetEventStatus(DEM_EVENT_IPC_FRAME_TIMEOUT, DEM_EVENT_STATUS_FAILED);
    }
    else
    {
        (void)Dem_SetEventStatus(DEM_EVENT_IPC_FRAME_TIMEOUT, DEM_EVENT_STATUS_PASSED);
        usable = TRUE;
    }

    return usable;
}

/*=====================================================================================
 * Internal: Static plausibility of a command (hardware bounds)
 *====================================================================================*/
static boolean SA_IsPlausible(const AiCommandType * const Command)
{
    boolean plausible = TRUE;

    /* A NaN fails no limit check, so the values have to be finite first */
    if ((SA_IsFiniteF32(Command->RequestedSteerAngle_deg) == FALSE) ||
        (SA_IsFiniteF32(Command->RequestedAcceleration_mps2) == FALSE) ||
        (SA_IsFiniteF32(Command->RequestedYawRate_radps) == FALSE) ||
        (SA_AbsF32(Command->RequestedSteerAngle_deg) > SA_Cal_MaxSteerAngle_deg) ||
        (Command->RequestedAcceleration_mps2 > SA_Cal_MaxAccel_mps2) ||
        (Command->RequestedAcceleration_mps2 < (-SA_Cal_MaxDecel_mps2)) ||
        (SA_AbsF32(Command->RequestedYawRate_radps) > SA_Cal_MaxYawRate_radps) ||
        (Command->AutonomyLevel > SA_Cal_MaxAutonomyLevel))
    {
        plausible = FALSE;
        (void)Dem_SetEventStatus(DEM_EVENT_AI_CMD_PLAUSIBILITY_FAILED, DEM_EVENT_STATUS_FAILED);
    }

    return plausible;
}

/*=====================================================================================
 * Internal: Dynamic Safety Envelope (μ-adaptive, speed-dependent)
 *  Returns FALSE for a violation. A steering request outside of the limit counts from the
 *  second cycle in a row; it is limited in the first one.
 *====================================================================================*/
static boolean SA_IsInsideEnvelope(
    SA_StateType * const           State,
    const AiCommandType * const    Command,
    const VehicleStateType * const Vehicle)
{
    boolean inside = TRUE;

    if (SA_AbsF32(Command->RequestedSteerAngle_deg) > State->MaxSteerAngle_deg)
    {
        State->ViolationCount = SA_IncSat(State->ViolationCount);
        if (State->ViolationCount >= SA_Cal_ViolationDebounce)
        {
            inside = FALSE;
        }
    }
    else
    {
        State->ViolationCount = 0U;
    }

    if (SA_AbsF32(Command->RequestedYawRate_radps) >
        SA_ComputeMaxYawRate_radps(Vehicle->RoadMuEstimate, Vehicle->VehicleSpeed_mps))
    {
        inside = FALSE;
    }

    return inside;
}

/*=====================================================================================
 * Internal: TRUE if the integrator asks for the end of the safe state in this cycle
 *  A request is used or dropped in the cycle in which it comes. It cannot end a safe state
 *  that begins later.
 *====================================================================================*/
static boolean SA_IsReleaseRequested(SA_StateType * const State)
{
    const boolean updated  = Rte_IsUpdated_ReleaseRequest_Data();
    boolean       request  = FALSE;
    boolean       released = FALSE;

    if (Rte_Read_ReleaseRequest_Data(&request) != RTE_E_OK)
    {
        SA_ReportCorruptedData(State);
    }
    else if ((updated == TRUE) && (request == TRUE))
    {
        released = TRUE;
    }
    else
    {
        /* No request */
    }

    return released;
}

/*=====================================================================================
 * Internal: Reject the command of this cycle
 *  Raises the mode and the DEM event, and captures the freeze frame.
 *====================================================================================*/
static void SA_RejectCommand(
    SA_StateType * const           State,
    const VehicleStateType * const Vehicle,
    float32                        SteerAngle_deg)
{
    Dem_FreezeFrameType ff;

    SA_RaiseMode(State, RTE_MODE_SafetyMode_SAFE_STATE);

    (void)Dem_SetEventStatus(DEM_EVENT_SAFETY_ENVELOPE_VIOLATED,
                              DEM_EVENT_STATUS_FAILED);

    ff.Timestamp_ms        = Os_GetTickMs();
    ff.VehicleSpeed_mps    = Vehicle->VehicleSpeed_mps;
    ff.YawRate_radps       = Vehicle->YawRate_radps;
    ff.SteerAngle_deg      = SteerAngle_deg;
    ff.LateralAccel_mps2   = Vehicle->LateralAccel_mps2;
    ff.SafeStateActive     = 1U;
    ff.AiCmdOverrideCount  = (uint8)State->RejectedCommands;
    ff.IPC_FrameSeqNum     = 0U;

    (void)Dem_SetFreezeFrameData(DEM_EVENT_SAFETY_ENVELOPE_VIOLATED, &ff);

    State->RejectedCommands = SA_IncSat(State->RejectedCommands);
}

/*=====================================================================================
 * SA_Init
 *====================================================================================*/
void SA_Init(void)
{
    SA_StateType state;

    SA_ResetState(&state, RTE_MODE_SafetyMode_SAFE_STATE);
    SA_StoreState(&state);
}

/*=====================================================================================
 * SA_Run10ms: Core AI Command Arbitration
 *====================================================================================*/
void SA_Run10ms(void)
{
    SA_StateType          state;
    AiCommandType         command;
    VehicleStateType      vehicle;
    SafeStateStatusType   chassis;
    ArbitrationResultType result;
    boolean               vehicleOk;
    boolean               commandOk;
    boolean               released;

    /* --- WDGM Checkpoint: Entry --- */
    (void)WdgM_CheckpointReached(WDGM_SE_SAFETY_ARBITRATOR, WDGM_CP_SA_ENTRY);

    /*------------------------------------------------------------------
     * STEP 1: State of the component and inputs
     *------------------------------------------------------------------*/
    SA_LoadState(&state);
    vehicleOk = SA_ReadVehicleState(&state, &vehicle);
    commandOk = SA_ReadCommand(&state, &command);
    released  = SA_IsReleaseRequested(&state);

    if (Rte_Read_SafeStateStatus_Data(&chassis) != RTE_E_OK)
    {
        SA_ReportCorruptedData(&state);
    }
    else if (chassis.Active == TRUE)
    {
        /* The safe state manager can stop the vehicle on its own. The safe state lasts
         * until the release then as well */
        SA_RaiseMode(&state, RTE_MODE_SafetyMode_SAFE_STATE);
    }
    else
    {
        /* The last command came from the driving function */
    }

    /*------------------------------------------------------------------
     * STEP 2: Static plausibility
     *------------------------------------------------------------------*/
    if (commandOk == TRUE)
    {
        commandOk = SA_IsPlausible(&command);
    }

    /* --- WDGM Checkpoint: Envelope Check --- */
    (void)WdgM_CheckpointReached(WDGM_SE_SAFETY_ARBITRATOR, WDGM_CP_SA_ENVELOPE_CHECK);

    /*------------------------------------------------------------------
     * STEP 3: Dynamic envelope. Without a valid state of the vehicle, step 4 rejects the
     *         command whatever comes out here
     *------------------------------------------------------------------*/
    if (commandOk == TRUE)
    {
        commandOk = SA_IsInsideEnvelope(&state, &command, &vehicle);
    }

    /*------------------------------------------------------------------
     * STEP 4: Arbitration decision
     *------------------------------------------------------------------*/
    result.MaxSteerAngle_deg = state.MaxSteerAngle_deg;
    result.Reserved          = 0U;

    if ((commandOk == FALSE) || (vehicleOk == FALSE) || (state.DataCorrupted == TRUE))
    {
        /* AI command REJECTED: engage safe state */
        SA_RejectCommand(&state, &vehicle, chassis.SteerAngle_deg);
        result.SafetyEnvelopeStatus = 2U;
        result.ArbitrationCount     = (state.RejectedCommands > 0xFFU) ? 0xFFU : (uint8)state.RejectedCommands;
    }
    else
    {
        /* AI command in order */
        (void)Dem_SetEventStatus(DEM_EVENT_SAFETY_ENVELOPE_VIOLATED,
                                  DEM_EVENT_STATUS_PASSED);
        (void)Dem_SetEventStatus(DEM_EVENT_AI_CMD_PLAUSIBILITY_FAILED,
                                  DEM_EVENT_STATUS_PASSED);
        if (released == TRUE)
        {
            state.Mode = RTE_MODE_SafetyMode_NORMAL;
        }
        result.SafetyEnvelopeStatus = (state.Mode == RTE_MODE_SafetyMode_NORMAL) ? (uint8)0U : (uint8)1U;
        result.ArbitrationCount     = 0U;
    }

    if (state.Mode == RTE_MODE_SafetyMode_NORMAL)
    {
        /* AI command ACCEPTED. The clamp to the dynamic envelope also covers the debounce
         * cycle: a steering request outside the envelope never reaches the chassis, while
         * the safe state waits for the second violation. */
        result.CommandedSteerAngle_deg    =
            SA_ClampF32(command.RequestedSteerAngle_deg, -state.MaxSteerAngle_deg, state.MaxSteerAngle_deg);
        result.CommandedAcceleration_mps2 = command.RequestedAcceleration_mps2;
        result.SafeStateActive            = FALSE;
    }
    else
    {
        /* Last angle of the chassis inside the present envelope. The safe state manager
         * returns the steering to zero from there */
        result.CommandedSteerAngle_deg    =
            SA_ClampF32(chassis.SteerAngle_deg, -state.MaxSteerAngle_deg, state.MaxSteerAngle_deg);
        result.CommandedAcceleration_mps2 = 0.0f;
        result.SafeStateActive            = TRUE;
    }

    /*------------------------------------------------------------------
     * STEP 5: Publish the result and the mode
     *------------------------------------------------------------------*/
    (void)Rte_Write_ArbitrationResult_Data(&result);
    (void)Rte_Switch_SafetyMode_Mode((Rte_ModeType_SafetyMode)state.Mode);
    state.DataCorrupted = FALSE;
    SA_StoreState(&state);

    /* --- WDGM Checkpoint: Exit --- */
    (void)WdgM_CheckpointReached(WDGM_SE_SAFETY_ARBITRATOR, WDGM_CP_SA_EXIT);
}

/*=====================================================================================
 * SA_Diag100ms: time in the safe state
 *====================================================================================*/
void SA_Diag100ms(void)
{
    SA_StateType state;

    SA_LoadState(&state);

    if (state.Mode != RTE_MODE_SafetyMode_NORMAL)
    {
        state.SafeStateTime_100ms = SA_IncSat(state.SafeStateTime_100ms);
    }
    else
    {
        state.SafeStateTime_100ms = 0U;
    }

    state.RejectedCommands = 0U;

    if (state.SafeStateTime_100ms > SA_Cal_SafeStateTimeout)
    {
        /* Safe state has been active for >10 seconds: log timeout event */
        (void)Dem_SetEventStatus(DEM_EVENT_SAFE_STATE_TIMEOUT,
                                  DEM_EVENT_STATUS_FAILED);
    }

    SA_StoreState(&state);
}

#define SAFETY_ARBITRATOR_STOP_SEC_CODE
#include "MemMap.h"

