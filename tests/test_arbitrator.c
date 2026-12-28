/**
 * =====================================================================================
 * @file        test_arbitrator.c
 * @brief       Unit tests of the safety arbitrator: static bounds, envelope, age of the
 *              inputs, release of the safe state, flipped bits, and what it records.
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
#include "Os.h"
#include "Rte_IpcHandler.h"
#include "Rte_SafeStateMgr.h"
#include "Rte_SafetyArbitrator.h"
#include "Rte_VehicleDynamics.h"
#include "Rte_VehicleIo.h"
#include "WdgM.h"
#include "sim_core.h"
#include "sim_vehicle.h"

static const float32 not_finite[3] = { NAN, INFINITY, -INFINITY };

/* The command reached the actuators unchanged */
static boolean passed_on(float32 Steer_deg, float32 Accel_mps2)
{
    const ChassisCommandType * const command = &SimVehicle.Command;

    return ((command->SafeStateActive == FALSE) && (is_same(command->CommandedSteerAngle_deg, Steer_deg) == TRUE) &&
            (is_same(command->CommandedAcceleration_mps2, Accel_mps2) == TRUE)) ? TRUE : FALSE;
}

/* One cycle without the scheduler. The watchdog manager must not see it: after such a cycle its
 * window would have one run of the chain too many */
static void run_direct(float32 Steer_deg, float32 Accel_mps2, float32 YawRate_radps)
{
    send_command(Steer_deg, Accel_mps2, YawRate_radps);
    run_components(RUNNABLES, NULL);
}

/* A command leads to the safe state in its first cycle, and the actuators get the first
 * command of the stop. Implausible: outside of the static bounds, which has its own event */
static boolean rejected(float32 Speed_mps, float32 Steer_deg, float32 Accel_mps2, float32 YawRate_radps, boolean Implausible)
{
    ArbitrationResultType result;

    start_driving(Speed_mps, 0.8f);
    if (passed_on(0.0f, 0.0f) == FALSE) { return FALSE; }

    result = run_command(Steer_deg, Accel_mps2, YawRate_radps);
    return ((result.SafeStateActive == TRUE) && (result.SafetyEnvelopeStatus == 2U) &&
            (result.CommandedSteerAngle_deg == 0.0f) && (result.CommandedAcceleration_mps2 == 0.0f) &&
            (event_failed(DEM_EVENT_SAFETY_ENVELOPE_VIOLATED) == TRUE) &&
            (event_failed(DEM_EVENT_AI_CMD_PLAUSIBILITY_FAILED) == Implausible) &&
            (stop_command_is(0.0f, 0U) == TRUE)) ? TRUE : FALSE;
}

/*=====================================================================================
 * Static bounds
 *====================================================================================*/
static int test_static_bounds(void)
{
    static const float32 slow[4] = { 0.0f, 0.5f, 0.99f, 1.0f };
    uint32 i;
    uint32 k;

    /* 1. The bounds themselves pass, at standstill and at walking speed, to both sides */
    for (i = 0U; i < 4U; i++)
    {
        start_driving(slow[i], 0.8f);
        for (k = 0U; k < 5U; k++)
        {
            (void)run_command(36.0f, 4.0f, 1.5f);
            CHECK(passed_on(36.0f, 4.0f) == TRUE, "Command at the bounds changed");
            (void)run_command(-36.0f, -12.0f, -1.5f);
            CHECK(passed_on(-36.0f, -12.0f) == TRUE, "Command at the bounds changed, other side");
        }
    }

    /* 2. Each value alone outside of its bound, or not a finite number */
    CHECK(rejected(0.0f,  36.1f, 0.0f, 0.0f, TRUE) == TRUE, "Steering above the lock angle");
    CHECK(rejected(0.0f, -36.1f, 0.0f, 0.0f, TRUE) == TRUE, "Steering above the lock angle, other side");
    CHECK(rejected(0.0f, 0.0f,   4.1f, 0.0f, TRUE) == TRUE, "Acceleration above the bound");
    CHECK(rejected(0.0f, 0.0f, -12.1f, 0.0f, TRUE) == TRUE, "Deceleration above the bound");
    CHECK(rejected(0.0f, 0.0f, 0.0f,   1.6f, TRUE) == TRUE, "Yaw rate above the bound");
    CHECK(rejected(0.0f, 0.0f, 0.0f,  -1.6f, TRUE) == TRUE, "Yaw rate above the bound, other side");
    for (i = 0U; i < 3U; i++)
    {
        CHECK(rejected(0.0f, not_finite[i], 0.0f, 0.0f, TRUE) == TRUE, "Non-finite steering");
        CHECK(rejected(0.0f, 0.0f, not_finite[i], 0.0f, TRUE) == TRUE, "Non-finite acceleration");
        CHECK(rejected(0.0f, 0.0f, 0.0f, not_finite[i], TRUE) == TRUE, "Non-finite yaw rate");
    }

    /* 3. The level of the driving function ends at SAE level 4 */
    for (i = 0U; i < 256U; i++)
    {
        const AiCommandType command = { .RequestedSteerAngle_deg = 1.0f, .AutonomyLevel = (uint8)i };

        start_driving(10.0f, 0.8f);
        (void)Rte_Write_IpcHandler_AiCommand_Data(&command);
        run_cycle();
        CHECK(last_result().SafeStateActive == ((i > 4U) ? TRUE : FALSE), "Range of the autonomy level");
    }
    return PASS;
}

/*=====================================================================================
 * Envelope
 *====================================================================================*/

/* Angle that needs 70 % of the friction in a curve: atan(0.7 * mu * g * L / v²) */
static double envelope_deg(double Speed_mps, double Friction)
{
    const double angle = atan2(0.70 * Friction * 9.81 * 2.85, Speed_mps * Speed_mps) * 57.29577951;

    return (angle < 36.0) ? angle : 36.0;
}

static int test_steering_envelope(void)
{
    static const float32 friction[4] = { 1.0f, 0.8f, 0.4f, 0.1f };
    ArbitrationResultType result;
    uint32 i;

    /* 4. From 0 to 40 m/s, on four roads and to both sides: a request for the lock angle is
     *    limited in the first cycle. The second one in a row leads to the safe state, if the
     *    limit is below the lock angle */
    for (i = 0U; i < 328U; i++)
    {
        const float32 speed = (float32)(i / 8U);
        const float32 mu    = friction[(i / 2U) % 4U];
        const double  limit = envelope_deg((double)speed, (double)mu);
        const float32 sign  = ((i % 2U) == 0U) ? 1.0f : -1.0f;

        start_driving(speed, mu);
        result = run_command(sign * 36.0f, 0.5f, 0.0f);
        CHECK(fabs((double)result.MaxSteerAngle_deg - limit) < 2.0e-4, "Limit of the steering angle");
        CHECK(passed_on(sign * result.MaxSteerAngle_deg, 0.5f) == TRUE, "Steering request not limited");
        CHECK(event_failed(DEM_EVENT_SAFETY_ENVELOPE_VIOLATED) == FALSE, "First violation reported");
        result = run_command(sign * 36.0f, 0.5f, 0.0f);
        CHECK(result.SafeStateActive == ((limit < 36.0) ? TRUE : FALSE), "Second violation");
    }

    /* 4b. A request inside the envelope starts the count of the violations again */
    start_driving(10.0f, 0.8f);
    for (i = 0U; i < 10U; i++)
    {
        CHECK(run_command(30.0f, 0.0f, 0.0f).SafeStateActive == FALSE, "Violations with a good command in between");
        CHECK(run_command(3.0f, 0.0f, 0.0f).SafeStateActive == FALSE, "Good command after a violation");
    }

    /* 4c. The smallest friction of the envelope is 0.1, the value of black ice. No smallest
     *     angle is added to it: at 30 m/s the limit is far below one degree */
    start_driving(30.0f, 0.0f);
    result = run_command(2.0f, 0.0f, 0.0f);
    CHECK(fabs((double)result.MaxSteerAngle_deg - envelope_deg(30.0, 0.1)) < 2.0e-4, "Limit without a friction estimate");
    CHECK((result.MaxSteerAngle_deg > 0.1f) && (result.MaxSteerAngle_deg < 0.2f), "Limit at 30 m/s on ice");
    return PASS;
}

static int test_yaw_envelope(void)
{
    uint32 i;

    /* 5. The yaw rate has no second cycle: 0.7 * mu * g / v is 0.549 rad/s here. It is not an
     *    implausible command */
    CHECK(rejected(10.0f, 0.0f, 0.0f,  0.56f, FALSE) == TRUE, "Yaw rate above the envelope");
    CHECK(rejected(10.0f, 0.0f, 0.0f, -0.56f, FALSE) == TRUE, "Yaw rate above the envelope, other side");
    start_driving(10.0f, 0.8f);
    for (i = 0U; i < 5U; i++)
    {
        (void)run_command(3.0f, 1.0f, ((i % 2U) == 0U) ? 0.54f : -0.54f);
        CHECK(passed_on(3.0f, 1.0f) == TRUE, "Yaw rate inside the envelope");
    }

    /* 5b. It begins at 2 m/s. Below, the static bound of 1.5 rad/s counts alone, and it stays
     *     the upper limit above */
    start_driving(1.9f, 0.0f);
    CHECK(run_command(0.0f, 0.0f, 1.5f).SafeStateActive == FALSE, "Yaw envelope below its smallest speed");
    start_driving(2.1f, 0.0f);
    CHECK(run_command(0.0f, 0.0f, 0.4f).SafeStateActive == TRUE, "No yaw envelope above its smallest speed");
    start_driving(2.1f, 1.0f);
    CHECK(run_command(0.0f, 0.0f, 1.5f).SafeStateActive == FALSE, "Yaw rate at the static bound");
    return PASS;
}

static int test_normal_operation(void)
{
    WdgM_GlobalStatusType status = WDGM_GLOBAL_STATUS_FAILED;
    ArbitrationResultType result;
    uint32 i;

    /* 6. Commands inside the envelope reach the actuators unchanged, in every cycle, and the
     *    supervision finds nothing */
    start_driving(10.0f, 0.8f);
    for (i = 0U; i < 200U; i++)
    {
        const float32 steer = (float32)(i % 9U) - 4.0f;

        result = run_command(steer, 0.5f, 0.1f);
        CHECK(passed_on(steer, 0.5f) == TRUE, "Command changed");
        CHECK((result.SafetyEnvelopeStatus == 0U) && (result.ArbitrationCount == 0U), "Status in normal operation");
        CHECK((WdgM_GetGlobalStatus(&status) == E_OK) && (status == WDGM_GLOBAL_STATUS_OK), "Supervision in normal operation");
    }
    CHECK(SimVehicle.Commands == SimVehicle.Cycles, "Cycle without a command to the actuators");
    CHECK(Rte_Mode_VehicleIo_SafetyMode_Mode() == RTE_MODE_SafetyMode_NORMAL, "Mode in normal operation");
    return PASS;
}

/*=====================================================================================
 * Age of the inputs
 *====================================================================================*/
static int test_command_age(void)
{
    static SimCore_PairsType state;
    uint32 i;

    /* 7. One cycle without a new command: the last one stays. This can happen again and again,
     *    because the two computers have different clocks */
    start_driving(10.0f, 0.8f);
    for (i = 0U; i < 10U; i++)
    {
        (void)run_command(3.0f, 1.0f, 0.1f);
        CHECK(passed_on(3.0f, 1.0f) == TRUE, "New command");
        run_cycle();
        CHECK(passed_on(3.0f, 1.0f) == TRUE, "One cycle without a command");
        CHECK(event_failed(DEM_EVENT_IPC_FRAME_TIMEOUT) == FALSE, "One missing command recorded");
    }

    /* 7b. The second one in a row leads to the safe state. New commands end the event, but not
     *     the safe state */
    run_cycle();
    CHECK(stop_command_is(3.0f, 0U) == TRUE, "Second cycle without a command");
    CHECK(event_failed(DEM_EVENT_IPC_FRAME_TIMEOUT) == TRUE, "Missing commands not recorded");
    CHECK(event_failed(DEM_EVENT_AI_CMD_PLAUSIBILITY_FAILED) == FALSE, "Old command reported as implausible");
    CHECK(run_command(3.0f, 1.0f, 0.1f).SafetyEnvelopeStatus == 1U, "Good command in the safe state");
    CHECK(stop_command_is(3.0f, 1U) == TRUE, "New command ends the safe state");
    CHECK(event_failed(DEM_EVENT_IPC_FRAME_TIMEOUT) == FALSE, "Event stays with new commands");

    /* 7c. Before the first command there is nothing to release */
    (void)start_device(10.0f);
    SimVehicle.Release = TRUE;
    run_cycle();
    CHECK((last_result().SafetyEnvelopeStatus == 2U) && (SimVehicle.Command.SafeStateActive == TRUE),
          "Released without a command");

    /* 7d. The age, bytes 8 to 11 of the state, does not start again from zero after its largest
     *     value: an old command never becomes a new one */
    SimCore_Record(&state, SA_Init);
    start_driving(10.0f, 0.8f);
    (void)run_command(3.0f, 1.0f, 0.1f);
    SimCore_StoreWord(&state, 8U, 0xFFFFFFFFU);
    run_cycle();
    CHECK(stop_command_is(3.0f, 0U) == TRUE, "Old command counts as a new one");
    return PASS;
}

/* Faults between the vehicle dynamics and the arbitrator */
static VehicleStateType faulty_vehicle;

static void write_vehicle_state(void)
{
    (void)Rte_Write_VehicleDynamics_VehicleState_Data(&faulty_vehicle);
}

/* After this read the state counts as not updated */
static void read_vehicle_state(void)
{
    (void)Rte_Read_SafetyArbitrator_VehicleState_Data(&faulty_vehicle);
}

static int test_vehicle_state(void)
{
    uint32 i;

    /* 8. Speed or friction not finite, sensors not consistent, or no new state in this cycle:
     *    the command is rejected, and the limit of the last good cycle stays */
    for (i = 0U; i < 8U; i++)
    {
        float32 limit;

        start_driving(10.0f, 0.8f);
        limit = run_command(3.0f, 1.0f, 0.1f).MaxSteerAngle_deg;
        read_vehicle_state();
        if (i < 3U)       { faulty_vehicle.VehicleSpeed_mps   = not_finite[i]; }
        else if (i < 6U)  { faulty_vehicle.RoadMuEstimate     = not_finite[i - 3U]; }
        else              { faulty_vehicle.SensorRedundancyOk = FALSE; }

        send_command(3.0f, 1.0f, 0.1f);
        run_components(3U, (i == 7U) ? read_vehicle_state : write_vehicle_state);
        CHECK(stop_command_is(3.0f, 0U) == TRUE, "Command passed on without a valid state of the vehicle");
        SimVehicle.Release = TRUE;
        run_direct(1.0f, 0.5f, 0.0f);
        CHECK(is_same(last_result().MaxSteerAngle_deg, limit) == TRUE, "Limit after an invalid state");
        CHECK(passed_on(1.0f, 0.5f) == TRUE, "No release after an invalid state");
    }

    /* 8b. The limit in the cycle of the fault itself */
    start_driving(10.0f, 0.4f);
    read_vehicle_state();
    faulty_vehicle.VehicleSpeed_mps = NAN;
    send_command(3.0f, 1.0f, 0.1f);
    run_components(3U, write_vehicle_state);
    CHECK(fabs((double)last_result().MaxSteerAngle_deg - envelope_deg(10.0, 0.4)) < 2.0e-4, "Limit without a valid state");
    return PASS;
}

/*=====================================================================================
 * Release of the safe state
 *====================================================================================*/
static int test_release(void)
{
    uint32 i;

    /* 9. After the start and after a rejection the safe state lasts until the request of the
     *    integrator. In the cycle of the request the command reaches the actuators */
    start_driving(10.0f, 0.8f);
    CHECK(run_command(1.0f, 0.5f, 1.0f).SafeStateActive == TRUE, "No safe state");
    for (i = 1U; i <= 10U; i++)
    {
        CHECK(run_command(1.0f, 0.5f, 0.0f).SafetyEnvelopeStatus == 1U, "Status while the release is missing");
        CHECK(stop_command_is(0.0f, i) == TRUE, "Safe state left without a release");
        CHECK(Rte_Mode_VehicleIo_SafetyMode_Mode() == RTE_MODE_SafetyMode_SAFE_STATE, "Mode in the safe state");
    }
    SimVehicle.Release = TRUE;
    CHECK(run_command(1.0f, 0.5f, 0.0f).SafetyEnvelopeStatus == 0U, "Status after the release");
    CHECK(passed_on(1.0f, 0.5f) == TRUE, "Command in the cycle of the release");
    CHECK(Rte_Mode_VehicleIo_SafetyMode_Mode() == RTE_MODE_SafetyMode_NORMAL, "Mode after the release");

    /* 9b. The next violation starts a new stop. A request in a cycle with a violation is
     *     dropped: it does not work later */
    CHECK(run_command(1.0f, 0.5f, 1.0f).SafeStateActive == TRUE, "No safe state after the release");
    CHECK(stop_command_is(1.0f, 0U) == TRUE, "New stop after the release");
    SimVehicle.Release = TRUE;
    CHECK(run_command(1.0f, 0.5f, 1.0f).SafeStateActive == TRUE, "Released with a violation");
    CHECK(run_command(1.0f, 0.5f, 0.0f).SafeStateActive == TRUE, "Earlier request works later");

    /* 9c. FALSE is no request */
    (void)Rte_Write_VehicleIo_ReleaseRequest_Data(FALSE);
    CHECK(run_command(1.0f, 0.5f, 0.0f).SafeStateActive == TRUE, "Released without a request");
    CHECK(stop_command_is(1.0f, 3U) == TRUE, "Stop disturbed by requests that do not work");
    return PASS;
}

/*=====================================================================================
 * Flipped bits
 *====================================================================================*/
static SimCore_PairsType fault_pairs;
static uint32            fault_bit;

static void flip_bit(void)
{
    SimCore_FlipBit(&fault_pairs, fault_bit);
}

/* Good commands. A bit flips before the runnable with the number Position. Returns the mode
 * at the end of this cycle, or the value for "not known" if the actuators got the wrong
 * command */
static Rte_ModeType_SafetyMode mode_after_flip(uint32 Position)
{
    Rte_ModeType_SafetyMode mode;
    boolean stopped;

    start_driving(10.0f, 0.8f);
    (void)run_command(3.0f, 1.0f, 0.0f);
    clear_event(DEM_EVENT_DATA_CORRUPTED);
    send_command(3.0f, 1.0f, 0.0f);
    run_components(Position, flip_bit);

    mode    = Rte_Mode_VehicleIo_SafetyMode_Mode();
    stopped = stop_command_is(3.0f, 0U);
    if (mode == RTE_MODE_SafetyMode_NORMAL) { stopped = passed_on(3.0f, 1.0f); }
    if (event_failed(DEM_EVENT_DATA_CORRUPTED) != (mode == RTE_MODE_SafetyMode_EMERGENCY)) { stopped = FALSE; }

    return (stopped == TRUE) ? mode : RTE_TRANSITION_SafetyMode;
}

static int test_state_bits(void)
{
    uint32 i;

    SimCore_Record(&fault_pairs, SA_Init);
    CHECK(fault_pairs.Count == 28U, "Size of the state");

    /* 10. Every bit of the state of the component: emergency, and braking in the same cycle.
     *     The integrator can release it like any other safe state */
    for (fault_bit = 0U; fault_bit < SimCore_BitCount(&fault_pairs); fault_bit++)
    {
        CHECK(mode_after_flip(3U) == RTE_MODE_SafetyMode_EMERGENCY, "Flipped bit in the state");
        run_direct(3.0f, 1.0f, 0.0f);
        CHECK(stop_command_is(3.0f, 1U) == TRUE, "Safe state after a flipped bit left without a release");
        CHECK(Rte_Mode_VehicleIo_SafetyMode_Mode() == RTE_MODE_SafetyMode_EMERGENCY, "Emergency lost without a release");
        SimVehicle.Release = TRUE;
        run_direct(3.0f, 1.0f, 0.0f);
        CHECK(passed_on(3.0f, 1.0f) == TRUE, "No release after a flipped bit");
        CHECK(Rte_Mode_VehicleIo_SafetyMode_Mode() == RTE_MODE_SafetyMode_NORMAL, "Mode after the release");

        /* 10b. Found by the 100 ms runnable: the emergency begins in the next cycle */
        clear_event(DEM_EVENT_DATA_CORRUPTED);
        flip_bit();
        SA_Diag100ms();
        CHECK(event_failed(DEM_EVENT_DATA_CORRUPTED) == TRUE, "Flipped bit not recorded by the 100 ms runnable");
        run_direct(3.0f, 1.0f, 0.0f);
        CHECK(stop_command_is(3.0f, 0U) == TRUE, "Flipped bit found by the 100 ms runnable");
        CHECK(Rte_Mode_VehicleIo_SafetyMode_Mode() == RTE_MODE_SafetyMode_EMERGENCY, "Mode after a flipped bit");

        /* 10c. A release in the cycle in which it is found has no effect, also not later */
        flip_bit();
        SimVehicle.Release = TRUE;
        for (i = 1U; i <= 2U; i++)
        {
            run_direct(3.0f, 1.0f, 0.0f);
            CHECK(stop_command_is(3.0f, i) == TRUE, "Released in the cycle of a flipped bit");
        }
    }
    return PASS;
}

static void write_command(void)     { send_command(3.0f, 1.0f, 0.0f); }
static void write_release(void)     { (void)Rte_Write_VehicleIo_ReleaseRequest_Data(FALSE); }

static void write_status(void)
{
    const SafeStateStatusType status = { .SteerAngle_deg = 3.0f };

    (void)Rte_Write_SafeStateMgr_SafeStateStatus_Data(&status);
}

static int test_port_bits(void)
{
    /* The ports that the component reads. Behind the data comes the update flag. A flag with
     * a flipped bit counts as a value that has not come */
    static const struct { void (*Write)(void); uint32 Bytes; Rte_ModeType_SafetyMode Flag; } port[4] = {
        { write_command,       16U, RTE_MODE_SafetyMode_NORMAL },
        { write_vehicle_state, 24U, RTE_MODE_SafetyMode_SAFE_STATE },
        { write_release,        1U, RTE_MODE_SafetyMode_NORMAL },
        { write_status,         8U, RTE_MODE_SafetyMode_NORMAL } };
    uint32 i;

    /* 11. Every bit of these ports, after the writer and before the component */
    for (i = 0U; i < 4U; i++)
    {
        SimCore_Record(&fault_pairs, port[i].Write);
        CHECK(fault_pairs.Count == (port[i].Bytes + ((i < 3U) ? 1U : 0U)), "Size of a port");
        for (fault_bit = 0U; fault_bit < SimCore_BitCount(&fault_pairs); fault_bit++)
        {
            CHECK(mode_after_flip(3U) == ((fault_bit < (port[i].Bytes * 16U)) ? RTE_MODE_SafetyMode_EMERGENCY : port[i].Flag),
                  "Flipped bit in a port");
        }
    }
    return PASS;
}

/* Runnables without the initialization: nothing has been stored */
static void start_device_at_10(void)
{
    (void)start_device(10.0f);
}

static int test_without_init(void)
{
    uint32 i;

    /* 12. No command of the driving function passes. The first cycle gives the components a
     *     valid state, and the safe state lasts until the release */
    SimCore_Record(&fault_pairs, start_device_at_10);
    CHECK(SimCore.Errors == 0U, "More doubly stored bytes than the tests can record");
    SimCore_Forget(&fault_pairs);
    for (i = 0U; i < 5U; i++)
    {
        run_direct(3.0f, 1.0f, 0.0f);
        CHECK(SimVehicle.Command.SafeStateActive == TRUE, "Command passed on without initialization");
        CHECK(SimVehicle.Command.CommandedAcceleration_mps2 <= -2.0f, "No braking without initialization");
        CHECK(Rte_Mode_VehicleIo_SafetyMode_Mode() == RTE_MODE_SafetyMode_EMERGENCY, "Mode without initialization");
    }
    CHECK(SimVehicle.Commands == 5U, "No command without initialization");
    return PASS;
}

/*=====================================================================================
 * Records
 *====================================================================================*/
static int test_records(void)
{
    uint32 i;

    /* 13. Number of rejected commands since the last run of the 100 ms runnable. It runs after
     *     the chain on every tenth cycle; the first cycle was the release */
    start_driving(10.0f, 0.8f);
    for (i = 2U; i <= 40U; i++)
    {
        const uint8 expected = (uint8)((i <= 10U) ? (i - 1U) : (((i - 1U) % 10U) + 1U));

        CHECK(run_command(0.0f, 0.0f, 1.0f).ArbitrationCount == expected, "Number of rejected commands");
        CHECK(SimVehicle.Command.ArbitrationCount == expected, "Number in the command to the actuators");
    }

    /* 13b. Without the 100 ms runnable it stops at 255 and does not start again at zero */
    start_driving(10.0f, 0.8f);
    for (i = 1U; i <= 300U; i++)
    {
        run_direct(0.0f, 0.0f, 1.0f);
        CHECK(SimVehicle.Command.ArbitrationCount == ((i < 255U) ? (uint8)i : 255U), "Number above 255");
    }

    /* 14. A safe state of more than 10 s is recorded. The time counts from its beginning, not
     *     from the start of the device */
    start_driving(10.0f, 0.8f);
    clear_event(DEM_EVENT_SAFE_STATE_TIMEOUT);
    for (i = 0U; i < 200U; i++) { SA_Diag100ms(); }
    CHECK(event_failed(DEM_EVENT_SAFE_STATE_TIMEOUT) == FALSE, "Time-out in normal operation");
    CHECK(run_command(0.0f, 0.0f, 1.0f).SafeStateActive == TRUE, "No safe state");
    for (i = 1U; i <= 150U; i++)
    {
        SA_Diag100ms();
        CHECK(event_failed(DEM_EVENT_SAFE_STATE_TIMEOUT) == ((i > 100U) ? TRUE : FALSE), "Time in the safe state");
    }
    return PASS;
}

static int test_freeze_frame(void)
{
    Dem_FreezeFrameType frame = { 0 };
    uint32 time_ms;
    uint32 i;

    /* 15. With the first violation the state of the vehicle and the last angle are recorded.
     *     The cycles after it do not change the frame */
    start_driving(10.0f, 0.8f);
    SimVehicle.Sensors.LateralAccel_mps2 = 6.0f;
    SimVehicle.Sensors.YawRate_radps     = 0.2f;
    for (i = 0U; i < 5U; i++) { (void)run_command(3.0f, 1.0f, 0.1f); }
    (void)run_command(5.0f, 1.0f, 1.0f);
    time_ms = Os_GetTickMs();
    SimVehicle_SetSensors(12.0f, 5.0f);
    for (i = 0U; i < 5U; i++) { (void)run_command(5.0f, 1.0f, 1.0f); }

    CHECK(Dem_GetFreezeFrameData(DEM_EVENT_SAFETY_ENVELOPE_VIOLATED, &frame) == E_OK, "No freeze frame");
    CHECK((frame.Timestamp_ms == time_ms) && (time_ms == 70U), "Time in the freeze frame");
    CHECK(fabsf(frame.VehicleSpeed_mps - 10.0f) < 1.0e-3f, "Speed in the freeze frame");
    CHECK(fabsf(frame.YawRate_radps - 0.14f) < 1.0e-3f, "Yaw rate in the freeze frame");
    CHECK(frame.LateralAccel_mps2 == 6.0f, "Lateral acceleration in the freeze frame");
    CHECK(frame.SteerAngle_deg == 3.0f, "Steering angle in the freeze frame");
    CHECK((frame.SafeStateActive == 1U) && (frame.AiCmdOverrideCount == 0U), "Safe state in the freeze frame");
    return PASS;
}

int test_arbitrator(void)
{
    if (test_freeze_frame() != PASS)      { return FAIL; }
    if (test_static_bounds() != PASS)     { return FAIL; }
    if (test_steering_envelope() != PASS) { return FAIL; }
    if (test_yaw_envelope() != PASS)      { return FAIL; }
    if (test_normal_operation() != PASS)  { return FAIL; }
    if (test_command_age() != PASS)       { return FAIL; }
    if (test_vehicle_state() != PASS)     { return FAIL; }
    if (test_release() != PASS)           { return FAIL; }
    if (test_state_bits() != PASS)        { return FAIL; }
    if (test_port_bits() != PASS)         { return FAIL; }
    if (test_without_init() != PASS)      { return FAIL; }
    if (test_records() != PASS)           { return FAIL; }

    printf("PASS: Safety arbitrator (bounds, envelope, age, release, flipped bits, records)\n");
    return PASS;
}
