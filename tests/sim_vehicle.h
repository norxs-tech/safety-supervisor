/**
 * =====================================================================================
 * @file        sim_vehicle.h
 * @brief       Model of the vehicle for the unit tests, in the place of VehicleIo_Port.c: the
 *              component of the integrator that reads the sensors and controls the actuators.
 *
 *              Without the model of the vehicle, the sensors show what the test has set. With
 *              it, speed, yaw rate and lateral acceleration follow the last command
 *              (single-track model without slip), so the tests can follow a stop of the vehicle.
 * @project     Autonomous Safety-Supervisor Gateway (SEooC)
 * @standards   ISO 26262-6 (unit verification)
 * @author      norxs-lab
 * @copyright   (c) 2026 norxs Technology LLC. All rights reserved.
 *              Contact: contact@norxs.com | https://www.norxs.com/
 * @license     SPDX-License-Identifier: LicenseRef-norxs-RI-1.0
 * =====================================================================================
 */

#ifndef SIM_VEHICLE_H
#define SIM_VEHICLE_H

#include "Rte_Type.h"

typedef struct
{
    /* Inputs of the safety components */
    RawSensorsType     Sensors;
    boolean            SendSensors;     /**< TRUE: a sample in every cycle               */
    float32            RoadFriction;    /**< Sent in every cycle, zero: not sent         */
    boolean            Release;         /**< TRUE: release the safe state in the next cycle */
    boolean            Model;           /**< TRUE: the sensors follow the command        */
    float32            Speed_mps;       /**< Of the model                                */
    /* Outputs */
    ChassisCommandType Command;         /**< Last one that reached the actuators         */
    uint32             Commands;        /**< Number of them                              */
    uint32             Cycles;          /**< Runs of VehicleIo_Write10ms()               */
} SimVehicle_StateType;

extern SimVehicle_StateType SimVehicle;

/** @brief Vehicle on a dry road that drives straight on with this speed. */
extern void SimVehicle_Start(float32 Speed_mps);

/** @brief Set the wheel speeds and the lateral acceleration for driving straight on. */
extern void SimVehicle_SetSensors(float32 Speed_mps, float32 LateralAccel_mps2);

#endif /* SIM_VEHICLE_H */
