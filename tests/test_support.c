/**
 * =====================================================================================
 * @file        test_support.c
 * @brief       Functions that several test groups use.
 * @project     Autonomous Safety-Supervisor Gateway (SEooC)
 * @standards   ISO 26262-6 (unit verification)
 * @author      norxs-lab
 * @copyright   (c) 2026 norxs Technology LLC. All rights reserved.
 *              Contact: contact@norxs.com | https://www.norxs.com/
 * @license     SPDX-License-Identifier: LicenseRef-norxs-RI-1.0
 * =====================================================================================
 */

#define RTE_CORE    /* Names of the access functions with the component */
#include <math.h>
#include <string.h>
#include "test_support.h"
#include "Os.h"
#include "Rte_IpcHandler.h"
#include "Rte_SafeStateMgr.h"
#include "Rte_SafetyArbitrator.h"
#include "Rte_VehicleDynamics.h"
#include "Rte_VehicleIo.h"
#include "sim_core.h"
#include "sim_hse.h"
#include "sim_network.h"
#include "sim_swt.h"
#include "sim_vehicle.h"

void reset_device(float32 Speed_mps)
{
    uint32 i;

    SimCore_Start();
    SimHse_Start();
    SimSwt_Start(0U, 0U);
    SimVehicle_Start(Speed_mps);
    Os_TickMs         = 0U;
    Os_TickMs_Inverse = 0U;
    for (i = 0U; i < TASKS; i++)
    {
        Os_Release[i]         = 0U;
        Os_Release_Inverse[i] = 0U;
    }
    Os_SuspendDepth = 0U;
    Os_SavedPrimask = 0U;
}

Std_ReturnType start_device(float32 Speed_mps)
{
    reset_device(Speed_mps);
    return Os_Start();
}

void run_millisecond(void)
{
    SimNetwork.Time_ns += 1000000ULL;
    SimSwt_Advance(1U);
    SimCore_RaiseInterrupt(Os_IncrementTick);
    Os_RunDueTasks();
}

void run_cycle(void)
{
    uint32 i;

    for (i = 0U; i < 10U; i++) { run_millisecond(); }
}

void run_components(uint32 Position, void (*Fault)(void))
{
    static void (* const runnable[RUNNABLES])(void) = {
        VehicleIo_Read10ms, IpcHandler_Run10ms, VD_Run10ms, SA_Run10ms, SSM_Run10ms, VehicleIo_Write10ms };
    uint32 i;

    for (i = 0U; i < RUNNABLES; i++)
    {
        if (i == Position) { Fault(); }
        runnable[i]();
    }
}

void send_command(float32 Steer_deg, float32 Accel_mps2, float32 YawRate_radps)
{
    const AiCommandType command = {
        .RequestedSteerAngle_deg = Steer_deg, .RequestedAcceleration_mps2 = Accel_mps2,
        .RequestedYawRate_radps = YawRate_radps, .AutonomyLevel = 4U };

    (void)Rte_Write_IpcHandler_AiCommand_Data(&command);
}

ArbitrationResultType last_result(void)
{
    ArbitrationResultType result = { 0 };

    (void)Rte_Read_SafeStateMgr_ArbitrationResult_Data(&result);
    return result;
}

ArbitrationResultType run_command(float32 Steer_deg, float32 Accel_mps2, float32 YawRate_radps)
{
    send_command(Steer_deg, Accel_mps2, YawRate_radps);
    run_cycle();
    return last_result();
}

void start_driving(float32 Speed_mps, float32 RoadFriction)
{
    (void)start_device(Speed_mps);
    SimVehicle.RoadFriction = RoadFriction;
    SimVehicle.Release      = TRUE;
    (void)run_command(0.0f, 0.0f, 0.0f);
}

/* Part of the return time that has passed */
static double stop_time(uint32 Cycle)
{
    return (Cycle < 50U) ? ((double)Cycle / 50.0) : 1.0;
}

double stop_angle_deg(float32 Start_deg, uint32 Cycle)
{
    const double time = stop_time(Cycle);

    return (double)Start_deg * (1.0 - (3.0 * time * time) + (2.0 * time * time * time));
}

boolean is_same(float32 Actual, float32 Expected)
{
    uint32 actual;
    uint32 expected;

    (void)memcpy(&actual, &Actual, sizeof(actual));
    (void)memcpy(&expected, &Expected, sizeof(expected));
    return (actual == expected) ? TRUE : FALSE;
}

boolean stop_command_is(float32 Start_deg, uint32 Cycle)
{
    const ChassisCommandType * const command = &SimVehicle.Command;
    const double accel = -2.0 - (1.5 * stop_time(Cycle));

    return ((command->SafeStateActive == TRUE) && (command->SafetyEnvelopeStatus == 2U) &&
            (fabs((double)command->CommandedSteerAngle_deg - stop_angle_deg(Start_deg, Cycle)) < 1.0e-5) &&
            (fabs((double)command->CommandedAcceleration_mps2 - accel) < 1.0e-6)) ? TRUE : FALSE;
}

boolean brake_is_held(void)
{
    const ChassisCommandType * const command = &SimVehicle.Command;

    return ((command->SafeStateActive == TRUE) && (command->CommandedSteerAngle_deg == 0.0f) &&
            (fabsf(command->CommandedAcceleration_mps2 + 6.4f) < 1.0e-6f)) ? TRUE : FALSE;
}

boolean event_failed(Dem_EventIdType EventId)
{
    uint8 uds = 0U;

    (void)Dem_GetEventUdsStatus(EventId, &uds);
    return ((uds & 0x01U) != 0U) ? TRUE : FALSE;
}

void clear_event(Dem_EventIdType EventId)
{
    (void)Dem_SetEventStatus(EventId, DEM_EVENT_STATUS_PASSED);
}
