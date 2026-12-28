/**
 * =====================================================================================
 * @file        SwcVehicleDynamics.c
 * @brief       AUTOSAR R25-11 SWC: Vehicle Dynamics & Sensor Fusion Implementation
 *
 *              Algorithm overview:
 *              ─────────────────────────────────────────────────────────────────
 *              0. Age and Values of the Sample
 *                 The integrator writes a sample to the port RawSensors in every cycle. One
 *                 cycle without a new sample is accepted. From the second one in a row on,
 *                 and after a sample with a NaN or an infinite value, the sensors count as
 *                 not valid. The values of the last good sample stay in the output.
 *
 *              1. ASIL D Wheel Speed Redundancy Check
 *                 During straight-line driving (|SteerAngle| < 2°), the left/right
 *                 wheel speed difference must remain below VD_WHEEL_SPEED_DELTA_THRESH.
 *                 Violation → DEM_EVENT_WHEEL_SPEED_DELTA_HIGH.
 *
 *              2. Kinematic Yaw Rate Estimation (left/right wheel speed difference)
 *                 ψ̇_kin = (v_R - v_L) / TrackWidth
 *                 where v_L, v_R = mean(FL,RL), mean(FR,RR) * WheelRadius
 *
 *              3. IMU Yaw Rate Plausibility Check
 *                 |ψ̇_gyro - ψ̇_kin| > VD_YAW_RATE_PLAUS_THRESH → DEM event
 *
 *              4. Friction Utilization (used as a lower bound of the road friction)
 *                 μ_used = sqrt(Ay² + Ax²) / g
 *                 Low-pass filtered: μ_filt = α*μ_raw + (1-α)*μ_prev
 *                 This is the friction the vehicle uses, not the friction the road offers.
 *                 At constant speed on a straight road it falls to the lower clamp and the
 *                 envelope becomes tight. The integrator therefore supplies an estimate
 *                 of the available friction on the port RoadFriction (AoU-08). The larger
 *                 value counts; an estimate older than 100 ms is not used.
 *                 If the value for the envelope stays below 0.25 for 100 ms, the event
 *                 DEM_EVENT_ROAD_MU_LOW_CONFIDENCE is recorded.
 *              ─────────────────────────────────────────────────────────────────
 * @project     Autonomous Safety-Supervisor Gateway (SEooC)
 * @standards   ISO 26262-6 ASIL D, AUTOSAR R25-11
 * @author      norxs-lab
 * @copyright   (c) 2026 norxs Technology LLC. All rights reserved.
 *              Contact: contact@norxs.com | https://www.norxs.com/
 * @license     SPDX-License-Identifier: LicenseRef-norxs-RI-1.0
 * =====================================================================================
 */

#include "Rte_VehicleDynamics.h"
#include "SwcVehicleDynamics.h"
#include "Dem.h"
#include "SafeData.h"
#include "WdgM.h"

/* Math library: MISRA C:2023 permissible for embedded targets with libm */
#include <float.h>
#include <math.h>

/*=====================================================================================
 * Calibration Parameters
 *====================================================================================*/
#define VEHICLE_DYNAMICS_START_SEC_CALIB_32
#include "MemMap.h"

static volatile const float32 VD_Cal_WheelRadius_m        = VD_WHEEL_RADIUS_M;
static volatile const float32 VD_Cal_TrackWidth_m         = VD_TRACK_WIDTH_M;
static volatile const float32 VD_Cal_WheelDeltaThresh_rps = VD_WHEEL_SPEED_DELTA_THRESH;
static volatile const float32 VD_Cal_YawPlausThresh_radps = VD_YAW_RATE_PLAUS_THRESH;
static volatile const float32 VD_Cal_MuFilterAlpha        = VD_MU_ESTIMATE_ALPHA;
static volatile const float32 VD_Cal_MuLowWarning         = 0.25f;
static volatile const float32 VD_Cal_SpeedLowThresh_mps   = VD_SPEED_LOW_THRESH_MPS;
static volatile const float32 VD_Cal_MaxLateralAccel_mps2 = 12.0f;
static volatile const float32 VD_Cal_MaxLongAccel_mps2    = 15.0f;
static volatile const float32 VD_Cal_MaxWheelSpeed_rps    = 260.0f;
static volatile const float32 VD_Cal_MaxYawRate_radps     = 3.5f;

/** @brief Cycles in a row that the last sample is used without a new one (×10ms) */
static volatile const uint32 VD_Cal_SampleMaxAge          = 1U;

/** @brief Cycles for which a friction estimate of the integrator counts (×10ms) */
static volatile const uint32 VD_Cal_FrictionMaxAge        = 10U;

#define VEHICLE_DYNAMICS_STOP_SEC_CALIB_32
#include "MemMap.h"

/** @brief Value of a counter that does not count any further */
#define VD_COUNTER_MAX              (0xFFFFU)

/** @brief Friction at the start, the smallest value of the estimate. A higher one would
 *         permit angles that no measurement supports */
#define VD_FRICTION_START           (0.05f)

/*=====================================================================================
 * State of the component, stored twice (SafeData.h)
 *====================================================================================*/
typedef struct
{
    RawSensorsType Sample;          /**< Last good sample, inside the ranges           */
    float32        UsedFriction;    /**< Filtered friction utilization                 */
    float32        RoadFriction;    /**< Last estimate of the integrator               */
    uint32         SampleAge;       /**< Cycles since the last good sample             */
    uint32         RoadFrictionAge; /**< Cycles since the last estimate                */
    uint32         WheelDeltaCount;
    uint32         YawErrorCount;
    uint32         LowFrictionCount;
} VD_StateType;

#define VEHICLE_DYNAMICS_START_SEC_VAR_INIT_UNSPECIFIED
#include "MemMap.h"

STATIC_TESTABLE volatile VD_StateType VD_State;
STATIC_TESTABLE volatile VD_StateType VD_State_Inverse;

#define VEHICLE_DYNAMICS_STOP_SEC_VAR_INIT_UNSPECIFIED
#include "MemMap.h"

/*=====================================================================================
 * Internal: Clamp float32 to range [min, max]
 *====================================================================================*/
#define VEHICLE_DYNAMICS_START_SEC_CODE
#include "MemMap.h"

static float32 VD_ClampF32(float32 val, float32 minVal, float32 maxVal)
{
    float32 result;

    if (val < minVal)
    {
        result = minVal;
    }
    else if (val > maxVal)
    {
        result = maxVal;
    }
    else
    {
        result = val;
    }

    return result;
}

/*=====================================================================================
 * Internal: Absolute value of float32 (avoids fabsf dependency on some toolchains)
 *====================================================================================*/
static float32 VD_AbsF32(float32 val)
{
    return (val < 0.0f) ? (-val) : (val);
}

/*=====================================================================================
 * Internal: FALSE for NaN and infinity
 *====================================================================================*/
static boolean VD_IsFiniteF32(float32 val)
{
    return ((val >= -FLT_MAX) && (val <= FLT_MAX)) ? TRUE : FALSE;
}

/*=====================================================================================
 * Internal: counter that stops at its maximum instead of wrapping to zero
 *====================================================================================*/
static uint32 VD_IncSat(uint32 count)
{
    return (count < VD_COUNTER_MAX) ? (count + 1U) : count;
}

/*=====================================================================================
 * Internal: State of the component
 *====================================================================================*/
static void VD_StoreState(const VD_StateType * const State)
{
    SafeData_Store((volatile uint8 *)&VD_State, (volatile uint8 *)&VD_State_Inverse,
                   (const uint8 *)State, (uint32)sizeof(VD_StateType));
}

/* State at the start and after a flipped bit. No sample counts until a new one comes */
static void VD_ResetState(VD_StateType * const State)
{
    static const VD_StateType start =
    {
        .UsedFriction    = VD_FRICTION_START,
        .SampleAge       = VD_COUNTER_MAX,
        .RoadFrictionAge = VD_COUNTER_MAX
    };

    *State = start;
}

/*=====================================================================================
 * Internal: Take over the sample of this cycle
 *  A sample with a NaN or an infinite value is not taken over: it would pass every range
 *  check and stay in the friction filter for good. Returns FALSE after a flipped bit.
 *====================================================================================*/
static boolean VD_ReadSample(VD_StateType * const State)
{
    const boolean  updated = Rte_IsUpdated_RawSensors_Data();
    RawSensorsType raw;
    boolean        intact  = TRUE;

    if (Rte_Read_RawSensors_Data(&raw) != RTE_E_OK)
    {
        intact = FALSE;
    }
    else if (updated == FALSE)
    {
        State->SampleAge = VD_IncSat(State->SampleAge);
    }
    else if ((VD_IsFiniteF32(raw.WheelFL_rps) == TRUE) &&
             (VD_IsFiniteF32(raw.WheelFR_rps) == TRUE) &&
             (VD_IsFiniteF32(raw.WheelRL_rps) == TRUE) &&
             (VD_IsFiniteF32(raw.WheelRR_rps) == TRUE) &&
             (VD_IsFiniteF32(raw.YawRate_radps) == TRUE) &&
             (VD_IsFiniteF32(raw.LateralAccel_mps2) == TRUE) &&
             (VD_IsFiniteF32(raw.LongAccel_mps2) == TRUE) &&
             (VD_IsFiniteF32(raw.SteerAngle_deg) == TRUE))
    {
        State->Sample.WheelFL_rps       = VD_ClampF32(raw.WheelFL_rps, 0.0f, VD_Cal_MaxWheelSpeed_rps);
        State->Sample.WheelFR_rps       = VD_ClampF32(raw.WheelFR_rps, 0.0f, VD_Cal_MaxWheelSpeed_rps);
        State->Sample.WheelRL_rps       = VD_ClampF32(raw.WheelRL_rps, 0.0f, VD_Cal_MaxWheelSpeed_rps);
        State->Sample.WheelRR_rps       = VD_ClampF32(raw.WheelRR_rps, 0.0f, VD_Cal_MaxWheelSpeed_rps);
        State->Sample.YawRate_radps     = VD_ClampF32(raw.YawRate_radps, -VD_Cal_MaxYawRate_radps, VD_Cal_MaxYawRate_radps);
        State->Sample.LateralAccel_mps2 = VD_ClampF32(raw.LateralAccel_mps2,
                                                      -VD_Cal_MaxLateralAccel_mps2, VD_Cal_MaxLateralAccel_mps2);
        State->Sample.LongAccel_mps2    = VD_ClampF32(raw.LongAccel_mps2,
                                                      -VD_Cal_MaxLongAccel_mps2, VD_Cal_MaxLongAccel_mps2);
        State->Sample.SteerAngle_deg    = raw.SteerAngle_deg;
        State->SampleAge                = 0U;
    }
    else
    {
        State->SampleAge = VD_COUNTER_MAX;
    }

    return intact;
}

/*=====================================================================================
 * Internal: Take over the friction estimate of the integrator, if there is a new one
 *  A value of zero or below, above one, or a NaN is ignored. Returns FALSE after a flipped
 *  bit.
 *====================================================================================*/
static boolean VD_ReadRoadFriction(VD_StateType * const State)
{
    const boolean updated = Rte_IsUpdated_RoadFriction_Data();
    float32       mu      = 0.0f;
    boolean       intact  = TRUE;

    State->RoadFrictionAge = VD_IncSat(State->RoadFrictionAge);

    if (Rte_Read_RoadFriction_Data(&mu) != RTE_E_OK)
    {
        intact = FALSE;
    }
    /* A NaN fails both comparisons */
    else if ((updated == TRUE) && (mu > 0.0f) && (mu <= 1.0f))
    {
        State->RoadFriction    = mu;
        State->RoadFrictionAge = 0U;
    }
    else
    {
        /* The last estimate counts until it is too old */
    }

    return intact;
}

/*=====================================================================================
 * Internal: ASIL D Wheel Speed Redundancy Check
 *  Left axle: average of FL and RL
 *  Right axle: average of FR and RR
 *  During near-straight driving: delta must be within threshold.
 *  Returns FALSE for a violation.
 *====================================================================================*/
static boolean VD_CheckWheelSpeedRedundancy(VD_StateType * const State)
{
    const float32 vLeft      = (State->Sample.WheelFL_rps + State->Sample.WheelRL_rps) * 0.5f;
    const float32 vRight     = (State->Sample.WheelFR_rps + State->Sample.WheelRR_rps) * 0.5f;
    boolean       consistent = TRUE;

    if ((VD_AbsF32(State->Sample.SteerAngle_deg) < 2.0f) &&
        (VD_AbsF32(vLeft - vRight) > VD_Cal_WheelDeltaThresh_rps))
    {
        State->WheelDeltaCount = VD_IncSat(State->WheelDeltaCount);
        if (State->WheelDeltaCount >= 3U) /* 3 consecutive 10ms cycles = 30ms debounce */
        {
            (void)Dem_SetEventStatus(DEM_EVENT_WHEEL_SPEED_DELTA_HIGH,
                                      DEM_EVENT_STATUS_FAILED);
            consistent = FALSE;
        }
    }
    else
    {
        if (State->WheelDeltaCount > 0U)
        {
            State->WheelDeltaCount--;
        }
        (void)Dem_SetEventStatus(DEM_EVENT_WHEEL_SPEED_DELTA_HIGH,
                                  DEM_EVENT_STATUS_PASSED);
    }

    return consistent;
}

/*=====================================================================================
 * Internal: IMU Plausibility Check
 *  Compares the gyroscope with the yaw rate from the wheel speeds. Returns FALSE for a
 *  violation.
 *====================================================================================*/
static boolean VD_CheckYawRatePlausibility(VD_StateType * const State, float32 speed_mps, float32 kinYawRate_radps)
{
    boolean plausible = TRUE;

    /* Only check plausibility above low-speed threshold */
    if (speed_mps > VD_Cal_SpeedLowThresh_mps)
    {
        if (VD_AbsF32(State->Sample.YawRate_radps - kinYawRate_radps) > VD_Cal_YawPlausThresh_radps)
        {
            State->YawErrorCount = VD_IncSat(State->YawErrorCount);
            if (State->YawErrorCount >= 5U) /* 50ms debounce */
            {
                (void)Dem_SetEventStatus(DEM_EVENT_YAW_RATE_IMPLAUSIBLE,
                                          DEM_EVENT_STATUS_FAILED);
                plausible = FALSE;
            }
        }
        else
        {
            State->YawErrorCount = 0U;
            (void)Dem_SetEventStatus(DEM_EVENT_YAW_RATE_IMPLAUSIBLE,
                                      DEM_EVENT_STATUS_PASSED);
        }
    }

    return plausible;
}

/*=====================================================================================
 * Internal: Friction for the envelope
 *  μ_used = sqrt(Ay² + Ax²) / g, clamped to [0.05, 1.0]
 *  Low-pass filter: μ_filt[n] = α*μ_raw + (1-α)*μ_filt[n-1]
 *  The larger one of this value and the estimate of the integrator counts.
 *====================================================================================*/
static float32 VD_EstimateRoadMu(VD_StateType * const State)
{
    const float32 totalAccel = sqrtf(
        (State->Sample.LateralAccel_mps2 * State->Sample.LateralAccel_mps2) +
        (State->Sample.LongAccel_mps2    * State->Sample.LongAccel_mps2));
    const float32 muRaw = VD_ClampF32(totalAccel / VD_GRAVITY_MPS2, 0.05f, 1.0f);
    float32       mu;

    State->UsedFriction = (VD_Cal_MuFilterAlpha * muRaw) +
                          ((1.0f - VD_Cal_MuFilterAlpha) * State->UsedFriction);
    mu = State->UsedFriction;

    if ((State->RoadFrictionAge < VD_Cal_FrictionMaxAge) && (State->RoadFriction > mu))
    {
        mu = State->RoadFriction;
    }

    return mu;
}

/*=====================================================================================
 * Internal: Record a low friction value of the envelope
 *  Judged after the estimate of the integrator has been taken into account: the friction in
 *  use alone is low on every straight road.
 *====================================================================================*/
static void VD_MonitorRoadMu(VD_StateType * const State, float32 mu)
{
    if (mu < VD_Cal_MuLowWarning)
    {
        State->LowFrictionCount = VD_IncSat(State->LowFrictionCount);
        if (State->LowFrictionCount >= 10U) /* 100ms continuous low-mu */
        {
            (void)Dem_SetEventStatus(DEM_EVENT_ROAD_MU_LOW_CONFIDENCE,
                                      DEM_EVENT_STATUS_FAILED);
        }
    }
    else
    {
        State->LowFrictionCount = 0U;
        (void)Dem_SetEventStatus(DEM_EVENT_ROAD_MU_LOW_CONFIDENCE,
                                  DEM_EVENT_STATUS_PASSED);
    }
}

/*=====================================================================================
 * VD_Init
 *====================================================================================*/
void VD_Init(void)
{
    VD_StateType state;

    VD_ResetState(&state);
    VD_StoreState(&state);
}

/*=====================================================================================
 * VD_Run10ms: Main 10ms Cyclic Runnable
 *====================================================================================*/
void VD_Run10ms(void)
{
    VD_StateType     state;
    VehicleStateType vehicle = { 0 };
    float32          speedLeft_mps;
    float32          speedRight_mps;
    float32          kinYawRate_radps;
    boolean          intact;
    boolean          wheelsOk;
    boolean          yawOk;

    /* --- WDGM Checkpoint: Entry --- */
    (void)WdgM_CheckpointReached(WDGM_SE_VEHICLE_DYNAMICS, WDGM_CP_VD_ENTRY);

    /*------------------------------------------------------------------
     * Step 1: State of the component and inputs. A flipped bit makes the sensors invalid in
     *         this cycle, also if a new sample has come
     *------------------------------------------------------------------*/
    intact = SafeData_Load((uint8 *)&state, (volatile uint8 *)&VD_State, (volatile uint8 *)&VD_State_Inverse,
                           (uint32)sizeof(VD_StateType));
    if (intact == FALSE)
    {
        VD_ResetState(&state);
    }
    if (VD_ReadSample(&state) == FALSE)
    {
        intact = FALSE;
    }
    if (VD_ReadRoadFriction(&state) == FALSE)
    {
        intact = FALSE;
    }
    if (intact == FALSE)
    {
        (void)Dem_SetEventStatus(DEM_EVENT_DATA_CORRUPTED, DEM_EVENT_STATUS_FAILED);
    }

    /*------------------------------------------------------------------
     * Step 2: Speed (mean of the wheels) and yaw rate from the wheel speeds:
     *         ψ̇_kin = (v_R - v_L) / TrackWidth
     *------------------------------------------------------------------*/
    speedLeft_mps    = ((state.Sample.WheelFL_rps + state.Sample.WheelRL_rps) * 0.5f) * VD_Cal_WheelRadius_m;
    speedRight_mps   = ((state.Sample.WheelFR_rps + state.Sample.WheelRR_rps) * 0.5f) * VD_Cal_WheelRadius_m;
    kinYawRate_radps = (speedRight_mps - speedLeft_mps) / VD_Cal_TrackWidth_m;

    vehicle.VehicleSpeed_mps  = (speedLeft_mps + speedRight_mps) * 0.5f;
    vehicle.YawRate_radps     = (state.Sample.YawRate_radps * 0.7f) + (kinYawRate_radps * 0.3f);
    vehicle.LateralAccel_mps2 = state.Sample.LateralAccel_mps2;
    vehicle.LongAccel_mps2    = state.Sample.LongAccel_mps2;

    /* --- WDGM Checkpoint: Sensor Fusion mid-point --- */
    (void)WdgM_CheckpointReached(WDGM_SE_VEHICLE_DYNAMICS, WDGM_CP_VD_SENSOR_FUSION);

    /*------------------------------------------------------------------
     * Step 3: Sensors against each other
     *------------------------------------------------------------------*/
    wheelsOk = VD_CheckWheelSpeedRedundancy(&state);
    yawOk    = VD_CheckYawRatePlausibility(&state, vehicle.VehicleSpeed_mps, kinYawRate_radps);

    if ((intact == TRUE) && (state.SampleAge <= VD_Cal_SampleMaxAge) &&
        (wheelsOk == TRUE) && (yawOk == TRUE))
    {
        vehicle.SensorRedundancyOk = TRUE;
        (void)Dem_SetEventStatus(DEM_EVENT_SENSOR_REDUNDANCY_FAIL,
                                  DEM_EVENT_STATUS_PASSED);
    }
    else
    {
        vehicle.SensorRedundancyOk = FALSE;
        (void)Dem_SetEventStatus(DEM_EVENT_SENSOR_REDUNDANCY_FAIL,
                                  DEM_EVENT_STATUS_FAILED);
    }

    /*------------------------------------------------------------------
     * Step 4: Friction
     *------------------------------------------------------------------*/
    vehicle.RoadMuEstimate = VD_EstimateRoadMu(&state);
    VD_MonitorRoadMu(&state, vehicle.RoadMuEstimate);

    /*------------------------------------------------------------------
     * Step 5: Publish the state of the vehicle
     *------------------------------------------------------------------*/
    (void)Rte_Write_VehicleState_Data(&vehicle);
    VD_StoreState(&state);

    /* --- WDGM Checkpoint: Exit --- */
    (void)WdgM_CheckpointReached(WDGM_SE_VEHICLE_DYNAMICS, WDGM_CP_VD_EXIT);
}

#define VEHICLE_DYNAMICS_STOP_SEC_CODE
#include "MemMap.h"

