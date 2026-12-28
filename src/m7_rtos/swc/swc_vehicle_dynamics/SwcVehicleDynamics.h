/**
 * =====================================================================================
 * @file        SwcVehicleDynamics.h
 * @brief       AUTOSAR R25-11 SWC: Vehicle Dynamics & Sensor Fusion, values of the vehicle.
 *              Ports and runnables are in Rte_VehicleDynamics.h.
 * @project     Autonomous Safety-Supervisor Gateway (SEooC)
 * @standards   ISO 26262-6 ASIL D, AUTOSAR R25-11
 * @author      norxs-lab
 * @copyright   (c) 2026 norxs Technology LLC. All rights reserved.
 *              Contact: contact@norxs.com | https://www.norxs.com/
 * @license     SPDX-License-Identifier: LicenseRef-norxs-RI-1.0
 * =====================================================================================
 */

#ifndef SWC_VEHICLE_DYNAMICS_H
#define SWC_VEHICLE_DYNAMICS_H

/*=====================================================================================
 * Vehicle Physical Constants (values of the calibration parameters)
 *====================================================================================*/
#define VD_WHEEL_RADIUS_M             (0.32f)    /**< Nominal wheel radius [m]          */
#define VD_WHEELBASE_M                (2.85f)    /**< Axle-to-axle distance [m]         */
#define VD_TRACK_WIDTH_M              (1.60f)    /**< Left-to-right wheel distance [m]  */
#define VD_GRAVITY_MPS2               (9.81f)    /**< Gravitational constant [m/s²]     */
#define VD_WHEEL_SPEED_DELTA_THRESH   (2.0f)     /**< Max L/R wheel speed delta [rad/s] */
#define VD_YAW_RATE_PLAUS_THRESH      (0.3f)     /**< Max yaw rate estimation error [rad/s] */
#define VD_SPEED_LOW_THRESH_MPS       (1.5f)     /**< Below this: skip yaw plausibility */
#define VD_MU_ESTIMATE_ALPHA          (0.05f)    /**< 1st order filter coeff for μ      */

#endif /* SWC_VEHICLE_DYNAMICS_H */
