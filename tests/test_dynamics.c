/**
 * =====================================================================================
 * @file        test_dynamics.c
 * @brief       Unit tests of the vehicle dynamics: age, values and ranges of a sample,
 *              sensors against each other, friction, flipped bits.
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
#include "test_support.h"
#include "Rte_SafetyArbitrator.h"
#include "Rte_VehicleDynamics.h"
#include "Rte_VehicleIo.h"
#include "SwcVehicleDynamics.h"
#include "sim_core.h"
#include "sim_vehicle.h"

static const float32 not_finite[3] = { NAN, INFINITY, -INFINITY };

/* Device after the start. Friction 0: the integrator sends no estimate */
static void start_dynamics(float32 Speed_mps, float32 LateralAccel_mps2, float32 RoadFriction)
{
    (void)start_device(Speed_mps);
    SimVehicle_SetSensors(Speed_mps, LateralAccel_mps2);
    SimVehicle.RoadFriction = RoadFriction;
    clear_event(DEM_EVENT_DATA_CORRUPTED);
}

/* State of the vehicle that the component publishes with the present sensor values */
static VehicleStateType published(void)
{
    VehicleStateType state = { 0 };

    (void)Rte_Read_SafetyArbitrator_VehicleState_Data(&state);
    return state;
}

/* One cycle of the component */
static VehicleStateType run_dynamics(void)
{
    VehicleIo_Read10ms();
    VD_Run10ms();
    return published();
}

static VehicleStateType run_dynamics_times(uint32 Cycles)
{
    uint32 i;

    for (i = 1U; i < Cycles; i++) { (void)run_dynamics(); }
    return run_dynamics();
}

static void set_wheels(float32 Left_rps, float32 Right_rps, float32 YawRate_radps, float32 Steer_deg)
{
    SimVehicle.Sensors = (RawSensorsType){
        .WheelFL_rps = Left_rps, .WheelFR_rps = Right_rps, .WheelRL_rps = Left_rps, .WheelRR_rps = Right_rps,
        .YawRate_radps = YawRate_radps, .SteerAngle_deg = Steer_deg };
}

static boolean near(float32 Value, float32 Expected)
{
    return (fabsf(Value - Expected) < 1.0e-3f) ? TRUE : FALSE;
}

/*=====================================================================================
 * Samples of the sensors
 *====================================================================================*/
static int test_sample_age(void)
{
    static SimCore_PairsType variables;
    VehicleStateType state;
    uint32 i;

    /* 1. Before the first sample the sensors are not valid */
    start_dynamics(20.0f, 0.0f, 0.8f);
    SimVehicle.SendSensors = FALSE;
    state = run_dynamics();
    CHECK((state.SensorRedundancyOk == FALSE) && (state.VehicleSpeed_mps == 0.0f), "Valid without a sample");

    /* 2. The first sample counts at once. Without a new one the last one counts for one more
     *    cycle. Its values stay in the output after that, but they are not valid */
    for (i = 0U; i < 60U; i++)
    {
        const boolean valid = ((i % 20U) < 11U) ? TRUE : FALSE;

        SimVehicle.SendSensors = ((i % 20U) < 10U) ? TRUE : FALSE;
        state = run_dynamics();
        CHECK(state.SensorRedundancyOk == valid, "Age of a sample");
        CHECK(event_failed(DEM_EVENT_SENSOR_REDUNDANCY_FAIL) != valid, "Event of a missing sample");
        CHECK(near(state.VehicleSpeed_mps, 20.0f) == TRUE, "Speed after the last sample");
    }
    CHECK(event_failed(DEM_EVENT_DATA_CORRUPTED) == FALSE, "Missing sample recorded as a flipped bit");

    /* 2b. The age, bytes 40 to 43 of the state, does not start again from zero after its largest
     *     value: an old sample never becomes a new one */
    SimCore_Record(&variables, VD_Init);
    start_dynamics(20.0f, 0.0f, 0.8f);
    CHECK(run_dynamics().SensorRedundancyOk == TRUE, "First sample");
    SimCore_StoreWord(&variables, 40U, 0xFFFFFFFFU);
    SimVehicle.SendSensors = FALSE;
    CHECK(run_dynamics().SensorRedundancyOk == FALSE, "Old sample counts as a new one");
    return PASS;
}

static int test_sample_not_finite(void)
{
    VehicleStateType state;
    uint32 i;

    /* 3. Each of the eight values alone, as NaN and as infinity of both signs: the sample is
     *    not taken over, and the good one before it does not count any more */
    for (i = 0U; i < 24U; i++)
    {
        float32 value[8] = { 30.0f, 30.0f, 30.0f, 30.0f, 0.0f, 0.0f, 0.0f, 0.0f };

        start_dynamics(10.0f, 0.0f, 0.0f);
        CHECK(run_dynamics().SensorRedundancyOk == TRUE, "Good sample refused");

        value[i / 3U] = not_finite[i % 3U];
        SimVehicle.Sensors = (RawSensorsType){
            .WheelFL_rps = value[0], .WheelFR_rps = value[1], .WheelRL_rps = value[2], .WheelRR_rps = value[3],
            .YawRate_radps = value[4], .LateralAccel_mps2 = value[5], .LongAccel_mps2 = value[6],
            .SteerAngle_deg = value[7] };
        state = run_dynamics();
        CHECK(state.SensorRedundancyOk == FALSE, "Non-finite sensor value accepted");
        CHECK(near(state.VehicleSpeed_mps, 10.0f) == TRUE, "Refused sample changed the speed");
        CHECK(near(state.RoadMuEstimate, 0.05f) == TRUE, "Refused sample changed the friction");

        SimVehicle.SendSensors = FALSE;
        CHECK(run_dynamics().SensorRedundancyOk == FALSE, "Sample from before the refused one counts again");
        SimVehicle.SendSensors = TRUE;
        SimVehicle_SetSensors(12.0f, 0.0f);
        state = run_dynamics();
        CHECK((state.SensorRedundancyOk == TRUE) && (near(state.VehicleSpeed_mps, 12.0f) == TRUE),
              "Good sample after a refused one");
    }
    return PASS;
}

static int test_sample_ranges(void)
{
    VehicleStateType state;
    uint32 i;

    /* 4. Wheel speeds have no sign: a value below zero counts as zero */
    start_dynamics(10.0f, 0.0f, 0.8f);
    SimVehicle.Sensors = (RawSensorsType){
        .WheelFL_rps = -10.0f, .WheelRL_rps = 10.0f, .WheelFR_rps = 10.0f, .WheelRR_rps = -10.0f };
    CHECK(near(run_dynamics().VehicleSpeed_mps, 5.0f * VD_WHEEL_RADIUS_M) == TRUE, "Wheel speed below zero");

    /* 5. Values above the range of a sensor are limited, to both sides. The yaw rate of the
     *    gyroscope has a weight of 70 % */
    for (i = 0U; i < 2U; i++)
    {
        const float32 sign = (i == 0U) ? 1.0f : -1.0f;

        set_wheels(1000.0f, 1000.0f, sign * 9.0f, 0.0f);
        SimVehicle.Sensors.LateralAccel_mps2 = sign * 99.0f;
        SimVehicle.Sensors.LongAccel_mps2    = sign * 99.0f;
        state = run_dynamics();
        CHECK(near(state.VehicleSpeed_mps, 260.0f * VD_WHEEL_RADIUS_M) == TRUE, "Wheel speed not limited");
        CHECK(near(state.YawRate_radps, sign * 3.5f * 0.7f) == TRUE, "Yaw rate not limited");
        CHECK(near(state.LateralAccel_mps2, sign * 12.0f) == TRUE, "Lateral acceleration not limited");
        CHECK(near(state.LongAccel_mps2, sign * 15.0f) == TRUE, "Longitudinal acceleration not limited");
    }

    /* 5b. Inside the range nothing changes. The wheels have a weight of 30 % in the yaw rate:
     *     0.32 m * 2 rad/s / 1.6 m = 0.4 rad/s */
    set_wheels(30.0f, 32.0f, 0.5f, 5.0f);
    SimVehicle.Sensors.LateralAccel_mps2 = 3.0f;
    SimVehicle.Sensors.LongAccel_mps2    = -4.0f;
    state = run_dynamics();
    CHECK(near(state.VehicleSpeed_mps, 31.0f * VD_WHEEL_RADIUS_M) == TRUE, "Speed");
    CHECK(near(state.YawRate_radps, (0.5f * 0.7f) + (0.4f * 0.3f)) == TRUE, "Yaw rate");
    CHECK((state.LateralAccel_mps2 == 3.0f) && (state.LongAccel_mps2 == -4.0f), "Accelerations");
    return PASS;
}

/*=====================================================================================
 * Sensors against each other
 *====================================================================================*/
static int test_wheel_speeds(void)
{
    uint32 i;

    /* 6. Left and right wheels with a difference of 3 rad/s on a straight road: a fault from
     *    the third cycle on, also after many good ones. It stays as long as the difference,
     *    and the first good sample ends it. The gyroscope agrees with the wheels here */
    start_dynamics(10.0f, 0.0f, 0.8f);
    CHECK(run_dynamics_times(20U).SensorRedundancyOk == TRUE, "Good sensors reported as faulty");
    set_wheels(30.0f, 33.0f, 0.6f, 0.0f);
    for (i = 0U; i < 600U; i++)
    {
        const boolean fault = (i >= 2U) ? TRUE : FALSE;

        CHECK(run_dynamics().SensorRedundancyOk != fault, "Debounce of the wheel speed difference");
        CHECK(event_failed(DEM_EVENT_WHEEL_SPEED_DELTA_HIGH) == fault, "Event of the wheel speed difference");
    }
    SimVehicle_SetSensors(10.0f, 0.0f);
    CHECK(run_dynamics().SensorRedundancyOk == TRUE, "Good sample after a difference refused");
    CHECK(event_failed(DEM_EVENT_WHEEL_SPEED_DELTA_HIGH) == FALSE, "Event stays after a good sample");

    /* 6b. The same difference in a curve is normal */
    start_dynamics(10.0f, 0.0f, 0.8f);
    set_wheels(30.0f, 33.0f, 0.6f, 10.0f);
    for (i = 0U; i < 20U; i++) { CHECK(run_dynamics().SensorRedundancyOk == TRUE, "Curve reported as a fault"); }

    /* 6c. The counter goes down by one for a good cycle: after two bad ones, a good one and
     *     another two bad ones it has reached three */
    start_dynamics(10.0f, 0.0f, 0.8f);
    for (i = 0U; i < 5U; i++)
    {
        set_wheels(30.0f, 33.0f, 0.6f, (i == 2U) ? 10.0f : 0.0f);
        CHECK((run_dynamics().SensorRedundancyOk == TRUE) == (i < 4U), "Good cycle clears the counter");
    }
    return PASS;
}

static int test_yaw_rate(void)
{
    uint32 i;

    /* 7. A yaw rate of 1 rad/s that the wheels do not show: a fault from the fifth cycle on.
     *    It stays, and the first good sample ends it */
    start_dynamics(10.0f, 0.0f, 0.8f);
    set_wheels(30.0f, 30.0f, 1.0f, 0.0f);
    for (i = 0U; i < 600U; i++)
    {
        const boolean fault = (i >= 4U) ? TRUE : FALSE;

        CHECK(run_dynamics().SensorRedundancyOk != fault, "Debounce of the yaw rate");
        CHECK(event_failed(DEM_EVENT_YAW_RATE_IMPLAUSIBLE) == fault, "Event of the yaw rate");
    }
    SimVehicle_SetSensors(10.0f, 0.0f);
    CHECK(run_dynamics().SensorRedundancyOk == TRUE, "Good sample after a yaw fault refused");
    CHECK(event_failed(DEM_EVENT_YAW_RATE_IMPLAUSIBLE) == FALSE, "Event of the yaw rate stays");

    /* 7b. The comparison begins at 1.5 m/s: below it the wheel speeds are too inaccurate */
    for (i = 0U; i < 40U; i++)
    {
        const float32 wheel = ((i < 20U) ? 1.4f : 1.6f) / VD_WHEEL_RADIUS_M;

        if ((i % 20U) == 0U) { start_dynamics(0.0f, 0.0f, 0.8f); }
        set_wheels(wheel, wheel, 1.0f, 0.0f);
        CHECK((run_dynamics().SensorRedundancyOk == TRUE) == (i < 24U), "Smallest speed of the yaw check");
    }
    return PASS;
}

/*=====================================================================================
 * Friction
 *====================================================================================*/
static int test_used_friction(void)
{
    /* 8. The friction in use: 4.905 m/s² are 0.5 g, from both accelerations together. It
     *    starts at its lower limit of 0.05 and ends at 1.0 */
    start_dynamics(20.0f, 0.0f, 0.0f);
    CHECK(near(run_dynamics().RoadMuEstimate, 0.05f) == TRUE, "Friction at the start");
    CHECK(near(run_dynamics_times(400U).RoadMuEstimate, 0.05f) == TRUE, "Lower limit of the friction");
    SimVehicle_SetSensors(20.0f, 4.905f);
    CHECK(near(run_dynamics_times(400U).RoadMuEstimate, 0.5f) == TRUE, "Friction from the lateral acceleration");
    SimVehicle.Sensors.LateralAccel_mps2 = 3.0f;
    SimVehicle.Sensors.LongAccel_mps2    = -4.0f;
    CHECK(near(run_dynamics_times(400U).RoadMuEstimate, 5.0f / 9.81f) == TRUE, "Friction from both accelerations");
    SimVehicle.Sensors.LateralAccel_mps2 = 12.0f;
    CHECK(near(run_dynamics_times(400U).RoadMuEstimate, 1.0f) == TRUE, "Upper limit of the friction");
    return PASS;
}

static int test_friction_estimate(void)
{
    /* Not a number, zero, below zero, above one */
    static const float32 wrong[6] = { NAN, INFINITY, -INFINITY, 0.0f, -0.5f, 1.01f };
    uint32 i;
    uint32 k;

    /* 9. An estimate above the friction in use counts for 100 ms. Values outside of the range
     *    are ignored and do not make the last one younger. The friction in use is 0.2 */
    start_dynamics(20.0f, 1.962f, 0.0f);
    (void)run_dynamics_times(400U);
    for (k = 0U; k <= 6U; k++)
    {
        (void)Rte_Write_VehicleIo_RoadFriction_Data(0.7f);
        CHECK(near(run_dynamics().RoadMuEstimate, 0.7f) == TRUE, "Friction estimate not used");
        for (i = 1U; i < 12U; i++)
        {
            if (k < 6U) { (void)Rte_Write_VehicleIo_RoadFriction_Data(wrong[k]); }
            CHECK(near(run_dynamics().RoadMuEstimate, (i < 10U) ? 0.7f : 0.2f) == TRUE, "Age of the friction estimate");
        }
    }

    /* 9b. The limit itself counts, and an estimate below the friction in use does not */
    SimVehicle.RoadFriction = 1.0f;
    CHECK(near(run_dynamics().RoadMuEstimate, 1.0f) == TRUE, "Friction of 1 refused");
    SimVehicle.RoadFriction = 0.1f;
    CHECK(near(run_dynamics().RoadMuEstimate, 0.2f) == TRUE, "Estimate below the friction in use");
    return PASS;
}

static int test_low_friction(void)
{
    uint32 i;

    /* 10. On a straight road the friction in use is low. With an estimate of the friction that
     *     the road offers this is no event */
    start_dynamics(20.0f, 0.0f, 0.25f);
    for (i = 0U; i < 100U; i++)
    {
        CHECK(near(run_dynamics().RoadMuEstimate, 0.25f) == TRUE, "Friction estimate not used");
        CHECK(event_failed(DEM_EVENT_ROAD_MU_LOW_CONFIDENCE) == FALSE, "Low friction recorded on a good road");
    }

    /* 10b. Without it the event comes in the tenth cycle and stays. A new estimate ends it, and
     *      the count starts again */
    start_dynamics(20.0f, 0.0f, 0.0f);
    for (i = 0U; i < 50U; i++)
    {
        const boolean low = (((i >= 9U) && (i < 24U)) || (i >= 43U)) ? TRUE : FALSE;

        if (i == 24U) { (void)Rte_Write_VehicleIo_RoadFriction_Data(0.25f); }
        (void)run_dynamics();
        CHECK(event_failed(DEM_EVENT_ROAD_MU_LOW_CONFIDENCE) == low, "Event of the low friction");
    }
    return PASS;
}

/*=====================================================================================
 * Flipped bits
 *====================================================================================*/
static int test_dynamics_bits(void)
{
    static SimCore_PairsType state;
    static SimCore_PairsType ports;
    uint32 bit;

    /* 11. Every bit of the state of the component: the sensors are not valid in the next
     *     cycle, although a new sample has come, and valid again in the one after it. The
     *     friction in use begins again at its start value */
    start_dynamics(10.0f, 0.0f, 0.8f);
    SimCore_Record(&state, VD_Init);
    CHECK(state.Count == 60U, "Size of the state");
    for (bit = 0U; bit < SimCore_BitCount(&state); bit++)
    {
        start_dynamics(10.0f, 0.0f, 0.0f);
        CHECK(run_dynamics().SensorRedundancyOk == TRUE, "Good sensors reported as faulty");
        SimCore_FlipBit(&state, bit);
        CHECK(run_dynamics().SensorRedundancyOk == FALSE, "Flipped bit in the state not found");
        CHECK(near(published().RoadMuEstimate, 0.05f) == TRUE, "Friction after a flipped bit");
        CHECK(event_failed(DEM_EVENT_DATA_CORRUPTED) == TRUE, "Flipped bit not recorded");
        CHECK(run_dynamics().SensorRedundancyOk == TRUE, "Sensors not valid after a flipped bit");
        CHECK(near(published().VehicleSpeed_mps, 10.0f) == TRUE, "Speed after a flipped bit");
    }

    /* 12. The same without VD_Init() */
    start_dynamics(10.0f, 0.0f, 0.8f);
    SimCore_Forget(&state);
    CHECK(run_dynamics().SensorRedundancyOk == FALSE, "Sensors valid without an initial state");
    CHECK(event_failed(DEM_EVENT_DATA_CORRUPTED) == TRUE, "Missing initial state not recorded");

    /* 13. Every bit of the two ports between the writer and the component: a sample of 32
     *     bytes, a friction value of 4, and an update flag after each. A flag with a flipped
     *     bit counts as a value that has not come */
    SimCore_Record(&ports, VehicleIo_Read10ms);
    CHECK(ports.Count == 38U, "Size of the ports");
    for (bit = 0U; bit < SimCore_BitCount(&ports); bit++)
    {
        const boolean flag = (((bit / 16U) == 32U) || ((bit / 16U) == 37U)) ? TRUE : FALSE;

        start_dynamics(10.0f, 0.0f, 0.8f);
        (void)run_dynamics();
        VehicleIo_Read10ms();
        SimCore_FlipBit(&ports, bit);
        VD_Run10ms();
        CHECK(published().SensorRedundancyOk == flag, "Flipped bit in a port");
        CHECK(event_failed(DEM_EVENT_DATA_CORRUPTED) != flag, "Event of a flipped bit in a port");
        CHECK(run_dynamics().SensorRedundancyOk == TRUE, "Sensors not valid after a flipped bit in a port");
    }
    return PASS;
}

int test_dynamics(void)
{
    if (test_sample_age() != PASS)        { return FAIL; }
    if (test_sample_not_finite() != PASS) { return FAIL; }
    if (test_sample_ranges() != PASS)     { return FAIL; }
    if (test_wheel_speeds() != PASS)      { return FAIL; }
    if (test_yaw_rate() != PASS)          { return FAIL; }
    if (test_used_friction() != PASS)     { return FAIL; }
    if (test_friction_estimate() != PASS) { return FAIL; }
    if (test_low_friction() != PASS)      { return FAIL; }
    if (test_dynamics_bits() != PASS)     { return FAIL; }

    printf("PASS: Vehicle dynamics (samples, redundancy, friction, flipped bits)\n");
    return PASS;
}
