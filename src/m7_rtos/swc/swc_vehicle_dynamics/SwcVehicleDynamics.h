/**
 * =====================================================================================
 * @file        SwcVehicleDynamics.h
 * @brief       AUTOSAR R25-11 SWC: Vehicle Dynamics & Sensor Fusion
 *              ASIL D sensor redundancy checks, wheel speed delta validation,
 *              yaw rate plausibility from the left/right wheel speed difference, and
 *              an estimate of the friction utilised by the vehicle.
 * @project     Autonomous Safety-Supervisor Gateway (SEooC)
 * @standards   ISO 26262-6 ASIL D, AUTOSAR R25-11
 * @author      norxs-lab
 * @copyright   (c) 2026 norxs Technology LLC. All rights reserved.
 *              Contact: contact@norxs.com | https://www.norxs.com/
 * @license     SPDX-License-Identifier: LicenseRef-norxs-RI-1.0
 * @history
 * Version      Date        Author          Modification
 * 0.9.0-RC1    2026-06-01  norxs-lab       V3.0 AUTOSAR R25-11 Refactoring
 * 0.10.0       2026-12-22  norxs-lab       Sensor input port, input port for the road friction
 * =====================================================================================
 */

#ifndef SWC_VEHICLE_DYNAMICS_H
#define SWC_VEHICLE_DYNAMICS_H

#include "Platform_Types.h"
#include "Rte_SafetyArbitrator.h"

/*=====================================================================================
 * Vehicle Physical Constants (calibration, XCP accessible via A2L)
 *====================================================================================*/
#define VD_WHEEL_RADIUS_M             (0.32f)    /**< Nominal wheel radius [m]          */
#define VD_WHEELBASE_M                (2.85f)    /**< Axle-to-axle distance [m]         */
#define VD_TRACK_WIDTH_M              (1.60f)    /**< Left-to-right wheel distance [m]  */
#define VD_GRAVITY_MPS2               (9.81f)    /**< Gravitational constant [m/s²]     */
#define VD_WHEEL_SPEED_DELTA_THRESH   (2.0f)     /**< Max L/R wheel speed delta [rad/s] */
#define VD_YAW_RATE_PLAUS_THRESH      (0.3f)     /**< Max yaw rate estimation error [rad/s] */
#define VD_SPEED_LOW_THRESH_MPS       (1.5f)     /**< Below this: skip yaw plausibility */
#define VD_MU_ESTIMATE_ALPHA          (0.05f)    /**< 1st order filter coeff for μ      */
#define VD_FRICTION_MAX_AGE_CYCLES    (10U)      /**< A friction estimate counts for 100ms */

/*=====================================================================================
 * Sensor Redundancy Check Status
 *====================================================================================*/
typedef uint8 VD_SensorStatusType;
#define VD_SENSOR_OK                  ((VD_SensorStatusType)0x00U)
#define VD_SENSOR_DELTA_VIOLATION     ((VD_SensorStatusType)0x01U)
#define VD_SENSOR_YAW_IMPLAUSIBLE     ((VD_SensorStatusType)0x02U)
#define VD_SENSOR_INVALID_RANGE       ((VD_SensorStatusType)0x03U)

/*=====================================================================================
 * Raw Sensor Values
 *====================================================================================*/
typedef struct
{
    float32 WheelFL_rps;            /**< Wheel speed front left     [rad/s]           */
    float32 WheelFR_rps;            /**< Wheel speed front right    [rad/s]           */
    float32 WheelRL_rps;            /**< Wheel speed rear left      [rad/s]           */
    float32 WheelRR_rps;            /**< Wheel speed rear right     [rad/s]           */
    float32 YawRate_radps;          /**< IMU yaw rate               [rad/s]           */
    float32 LateralAccel_mps2;      /**< IMU lateral acceleration   [m/s²]            */
    float32 LongAccel_mps2;         /**< IMU longitudinal acceleration [m/s²]         */
    float32 SteerAngle_deg;         /**< Measured steering angle    [deg]             */
} VD_RawSensorsType;

/*=====================================================================================
 * API Declarations
 *====================================================================================*/

/**
 * @brief  Set the raw sensor values for the next 10ms cycle.
 *         Called by the integrator's sensor driver before the runnable. Until the first
 *         call the module reports the sensors as not valid.
 * @param  Raw  [in]  Sensor values; NULL is ignored.
 */
extern void VD_SetRawSensors(const VD_RawSensorsType * const Raw);

/**
 * @brief  Set the integrator's estimate of the friction that the road offers.
 *         The larger of this value and the friction in use enters the envelope. The value
 *         counts for VD_FRICTION_MAX_AGE_CYCLES cycles, then the friction in use counts alone.
 * @param  Mu  [in]  Friction coefficient, above 0 and up to 1.
 * @return E_OK, or E_NOT_OK for a value outside this range or a NaN, which is ignored.
 */
extern Std_ReturnType VD_SetRoadFriction(float32 Mu);

/**
 * @brief  Initialize Vehicle Dynamics SWC. Resets all state and calibration.
 * @req    AUTOSAR R25-11 SWS_RTE Init Runnable
 */
extern void VD_Init(void);

/**
 * @brief  10ms cyclic runnable: Sensor Fusion and Dynamics Estimation.
 *         1. Uses the sensor values from VD_SetRawSensors
 *         2. Performs ASIL D left/right delta check
 *         3. Computes kinematic yaw rate from wheel speeds
 *         4. Validates against IMU gyro yaw rate
 *         5. Estimates the utilised friction
 *         6. Writes fused state via Rte_Write
 * @req    SWS_RTE_00151
 */
extern void Rte_Runnable_VehicleDynamics_10ms(void);

#endif /* SWC_VEHICLE_DYNAMICS_H */
