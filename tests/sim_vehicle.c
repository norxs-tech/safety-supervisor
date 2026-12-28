/**
 * =====================================================================================
 * @file        sim_vehicle.c
 * @brief       Model of the vehicle for the unit tests.
 * @project     Autonomous Safety-Supervisor Gateway (SEooC)
 * @standards   ISO 26262-6 (unit verification)
 * @author      norxs-lab
 * @copyright   (c) 2026 norxs Technology LLC. All rights reserved.
 *              Contact: contact@norxs.com | https://www.norxs.com/
 * @license     SPDX-License-Identifier: LicenseRef-norxs-RI-1.0
 * =====================================================================================
 */

#include <math.h>
#include "sim_vehicle.h"
#include "Rte_VehicleIo.h"

#define WHEEL_RADIUS_M      (0.32f)
#define WHEELBASE_M         (2.85f)
#define TRACK_WIDTH_M       (1.60f)
#define CYCLE_S             (0.01f)
#define RAD_PER_DEG         (0.01745329f)

SimVehicle_StateType SimVehicle;

void SimVehicle_SetSensors(float32 Speed_mps, float32 LateralAccel_mps2)
{
    const float32 wheel = Speed_mps / WHEEL_RADIUS_M;

    SimVehicle.Sensors = (RawSensorsType){
        .WheelFL_rps = wheel, .WheelFR_rps = wheel, .WheelRL_rps = wheel, .WheelRR_rps = wheel,
        .LateralAccel_mps2 = LateralAccel_mps2 };
}

void SimVehicle_Start(float32 Speed_mps)
{
    SimVehicle = (SimVehicle_StateType){ .SendSensors = TRUE, .RoadFriction = 0.8f, .Speed_mps = Speed_mps };
    SimVehicle_SetSensors(Speed_mps, 0.0f);
}

/* One cycle of the model with the last command to the actuators */
static void follow_command(void)
{
    const ChassisCommandType *command = &SimVehicle.Command;
    float32 yaw;
    float32 difference;

    SimVehicle.Speed_mps = fmaxf(SimVehicle.Speed_mps + (command->CommandedAcceleration_mps2 * CYCLE_S), 0.0f);
    yaw        = SimVehicle.Speed_mps * tanf(command->CommandedSteerAngle_deg * RAD_PER_DEG) / WHEELBASE_M;
    difference = yaw * TRACK_WIDTH_M / (2.0f * WHEEL_RADIUS_M);

    SimVehicle_SetSensors(SimVehicle.Speed_mps, SimVehicle.Speed_mps * yaw);
    SimVehicle.Sensors.WheelFL_rps -= difference;
    SimVehicle.Sensors.WheelRL_rps -= difference;
    SimVehicle.Sensors.WheelFR_rps += difference;
    SimVehicle.Sensors.WheelRR_rps += difference;
    SimVehicle.Sensors.YawRate_radps  = yaw;
    SimVehicle.Sensors.LongAccel_mps2 = command->CommandedAcceleration_mps2;
    SimVehicle.Sensors.SteerAngle_deg = command->CommandedSteerAngle_deg;
}

void VehicleIo_Read10ms(void)
{
    if (SimVehicle.Model == TRUE)       { follow_command(); }
    if (SimVehicle.SendSensors == TRUE) { (void)Rte_Write_RawSensors_Data(&SimVehicle.Sensors); }
    if (SimVehicle.RoadFriction != 0.0f) { (void)Rte_Write_RoadFriction_Data(SimVehicle.RoadFriction); }
    if (SimVehicle.Release == TRUE)
    {
        (void)Rte_Write_ReleaseRequest_Data(TRUE);
        SimVehicle.Release = FALSE;
    }
}

/* Every command counts, and a cycle without one shows as a difference of the two numbers */
void VehicleIo_Write10ms(void)
{
    const boolean      updated = Rte_IsUpdated_ChassisCommand_Data();
    ChassisCommandType command;

    SimVehicle.Cycles++;
    if ((Rte_Read_ChassisCommand_Data(&command) == RTE_E_OK) && (updated == TRUE))
    {
        SimVehicle.Command = command;
        SimVehicle.Commands++;
    }
}
