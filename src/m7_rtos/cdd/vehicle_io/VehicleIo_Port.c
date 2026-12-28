/**
 * =====================================================================================
 * @file        VehicleIo_Port.c
 * @brief       Component for the sensors and actuators of the vehicle, default version.
 *
 *              The integrator replaces this file. The default version reads no sensor and
 *              controls no actuator, so the safety components stay in the safe state.
 *
 *              VehicleIo_Read10ms() is the first runnable of the cycle. The version of the
 *              integrator writes here:
 *                Rte_Write_RawSensors_Data()      in every cycle with a new sample,
 *                Rte_Write_RoadFriction_Data()    with every new estimate (AoU-08),
 *                Rte_Write_ReleaseRequest_Data()  TRUE to end the safe state (AoU-14).
 *
 *              VehicleIo_Write10ms() is the last runnable of the cycle. The version of the
 *              integrator sends the command of the port ChassisCommand only if
 *              Rte_IsUpdated_ChassisCommand_Data() returns TRUE and Rte_Read_ChassisCommand_
 *              Data() returns RTE_E_OK. In any other case it sends nothing, and the receivers
 *              take their safe state (AoU-04).
 * @project     Autonomous Safety-Supervisor Gateway (SEooC)
 * @standards   ISO 26262-6 ASIL D, AUTOSAR R25-11
 * @author      norxs-lab
 * @copyright   (c) 2026 norxs Technology LLC. All rights reserved.
 *              Contact: contact@norxs.com | https://www.norxs.com/
 * @license     SPDX-License-Identifier: LicenseRef-norxs-RI-1.0
 * =====================================================================================
 */

#include "Rte_VehicleIo.h"

void VehicleIo_Read10ms(void)
{
    /* No sensor */
}

void VehicleIo_Write10ms(void)
{
    /* No actuator */
}
