/**
 * =====================================================================================
 * @file        test_safe_state.c
 * @brief       Unit tests of the safe state manager: what starts the controlled stop,
 *              steering return, deceleration, standstill, flipped bits. Also writes the
 *              values of the figures in docs/img.
 * @project     Autonomous Safety-Supervisor Gateway (SEooC)
 * @standards   ISO 26262-6 (unit verification)
 * @author      norxs-lab
 * @copyright   (c) 2026 norxs Technology LLC. All rights reserved.
 *              Contact: contact@norxs.com | https://www.norxs.com/
 * @license     SPDX-License-Identifier: LicenseRef-norxs-RI-1.0
 * =====================================================================================
 */

#define RTE_CORE    /* Names of the access functions with the component */
#include <fcntl.h>
#include <math.h>
#include <sys/stat.h>
#include <unistd.h>
#include "test_support.h"
#include "Rte_SafeStateMgr.h"
#include "Rte_SafetyArbitrator.h"
#include "Rte_VehicleDynamics.h"
#include "Rte_VehicleIo.h"
#include "WdgM.h"
#include "sim_core.h"
#include "sim_vehicle.h"

/* A command of the driving function reached the actuators */
static boolean passed_on(float32 Steer_deg, float32 Accel_mps2)
{
    const ChassisCommandType * const command = &SimVehicle.Command;

    return ((command->SafeStateActive == FALSE) && (is_same(command->CommandedSteerAngle_deg, Steer_deg) == TRUE) &&
            (is_same(command->CommandedAcceleration_mps2, Accel_mps2) == TRUE)) ? TRUE : FALSE;
}

/*=====================================================================================
 * Beginning of the controlled stop
 *====================================================================================*/
static int test_start(void)
{
    uint32 i;

    /* 1. The device starts in the safe state and brakes, although the commands are good. The
     *    release ends it */
    (void)start_device(10.0f);
    for (i = 1U; i <= 60U; i++)
    {
        (void)run_command(3.0f, 1.0f, 0.0f);
        CHECK(stop_command_is(0.0f, i) == TRUE, "Command after the start");
        CHECK(Rte_Mode_VehicleIo_SafetyMode_Mode() == RTE_MODE_SafetyMode_SAFE_STATE, "Mode after the start");
    }
    SimVehicle.Release = TRUE;
    (void)run_command(3.0f, 1.0f, 0.0f);
    CHECK(passed_on(3.0f, 1.0f) == TRUE, "Command after the first release");
    return PASS;
}

/* Faults between the arbitrator and the safe state manager */
static Rte_ModeType_SafetyMode forced_mode;

static void force_mode(void)
{
    (void)Rte_Switch_SafetyArbitrator_SafetyMode_Mode(forced_mode);
}

static void force_flag(void)
{
    ArbitrationResultType result = last_result();

    result.SafeStateActive = TRUE;
    (void)Rte_Write_SafetyArbitrator_ArbitrationResult_Data(&result);
}

/* After this read the result counts as not updated */
static void read_result(void)
{
    (void)last_result();
}

static void break_program_flow(void)
{
    (void)WdgM_CheckpointReached(WDGM_SE_SAFETY_ARBITRATOR, WDGM_CP_SA_ENTRY);
}

static int test_triggers(void)
{
    static const struct { void (*Fault)(void); Rte_ModeType_SafetyMode Mode; } trigger[6] = {
        { force_mode,         RTE_MODE_SafetyMode_SAFE_STATE },
        { force_mode,         RTE_MODE_SafetyMode_EMERGENCY },
        { force_flag,         RTE_MODE_SafetyMode_NORMAL },
        { read_result,        RTE_MODE_SafetyMode_NORMAL },
        { break_program_flow, RTE_MODE_SafetyMode_NORMAL },
        { WdgM_PerformReset,  RTE_MODE_SafetyMode_NORMAL } };
    uint32 i;
    uint32 k;

    /* 2. Each of these alone starts the stop in the same cycle: the mode, the flag of the
     *    arbitrator, a missing result, a failure found by the watchdog manager, and a
     *    requested reset. It goes on after the fault, because the arbitrator learns of it */
    for (i = 0U; i < 6U; i++)
    {
        start_driving(10.0f, 0.8f);
        (void)run_command(-3.0f, 1.0f, 0.0f);
        clear_event(DEM_EVENT_SAFE_STATE_ENTRY);
        forced_mode = trigger[i].Mode;
        for (k = 0U; k <= 60U; k++)
        {
            send_command(-3.0f, 1.0f, 0.0f);
            run_components((k == 0U) ? 4U : RUNNABLES, trigger[i].Fault);
            CHECK(stop_command_is(-3.0f, k) == TRUE, "Stop after a fault behind the arbitrator");
        }
        CHECK(event_failed(DEM_EVENT_SAFE_STATE_ENTRY) == TRUE, "Beginning of the stop not recorded");
        CHECK(Rte_Mode_VehicleIo_SafetyMode_Mode() == RTE_MODE_SafetyMode_SAFE_STATE, "Arbitrator does not follow");
    }
    return PASS;
}

/*=====================================================================================
 * Steering return and deceleration
 *====================================================================================*/
static int test_stop(void)
{
    uint32 limited = 0U;
    uint32 i;

    /* 3. From the cycle of the rejection on, every command agrees with the formulas. At the
     *    end the angle is zero, and the deceleration stays */
    start_driving(10.0f, 0.8f);
    (void)run_command(6.0f, 0.0f, 0.0f);
    for (i = 0U; i <= 300U; i++)
    {
        (void)run_command(6.0f, 0.0f, 1.0f);
        CHECK(stop_command_is(6.0f, i) == TRUE, "Steering or deceleration during the stop");
    }
    CHECK((SimVehicle.Command.CommandedSteerAngle_deg == 0.0f) && (SimVehicle.Command.CommandedAcceleration_mps2 == -3.5f),
          "End of the return");

    /* 4. The angle never leaves the envelope of the present cycle. Here the friction estimate
     *    ends with the last good command, so the envelope shrinks during the return. To both
     *    sides */
    for (i = 0U; i < 122U; i++)
    {
        const float32 start = (i < 61U) ? 8.0f : -8.0f;
        const uint32  cycle = i % 61U;
        double limit;
        double angle;

        if (cycle == 0U)
        {
            start_driving(10.0f, 0.8f);
            (void)run_command(start, 0.0f, 0.0f);
            SimVehicle.RoadFriction = 0.0f;
        }
        limit = (double)run_command(start, 0.0f, 1.0f).MaxSteerAngle_deg;
        angle = fmax(-limit, fmin(limit, stop_angle_deg(start, cycle)));
        CHECK(fabs((double)SimVehicle.Command.CommandedSteerAngle_deg - angle) < 1.0e-5, "Angle outside of the envelope");
        if (fabs(angle) >= limit) { limited++; }
    }
    CHECK((limited > 40U) && (limited < 80U), "Envelope has not limited the return");
    return PASS;
}

/*=====================================================================================
 * Standstill
 *====================================================================================*/
static int test_standstill(void)
{
    uint32 i;
    uint32 k;

    /* 5. The speed is zero before the first sample, also after a reset during the journey. That
     *    is no standstill: the ramp goes on until a valid speed comes */
    (void)start_device(0.0f);
    SimVehicle.SendSensors = FALSE;
    for (i = 1U; i <= 100U; i++)
    {
        SimVehicle.SendSensors = (i == 100U) ? TRUE : FALSE;
        run_cycle();
        CHECK(stop_command_is(0.0f, i) == TRUE, "Standstill without valid sensors");
    }
    run_cycle();
    CHECK(brake_is_held() == TRUE, "Brake not held at standstill");

    /* 6. The vehicle stands below 0.5 m/s. The brake is held from the next cycle on */
    for (i = 0U; i < 2U; i++)
    {
        start_driving(15.0f, 0.8f);
        (void)run_command(0.0f, 0.0f, 1.0f);
        CHECK(event_failed(DEM_EVENT_SAFE_STATE_ENTRY) == TRUE, "Beginning of the stop not recorded");
        SimVehicle_SetSensors((i == 0U) ? 0.51f : 0.49f, 0.0f);
        for (k = 1U; k <= 20U; k++)
        {
            (void)run_command(1.0f, 0.5f, 0.0f);
            CHECK((((i == 1U) && (k > 1U)) ? brake_is_held() : stop_command_is(0.0f, k)) == TRUE, "Speed of the standstill");
        }
        CHECK(event_failed(DEM_EVENT_SAFE_STATE_ENTRY) == ((i == 0U) ? TRUE : FALSE), "End of the stop not recorded");
    }

    /* 6b. The brake stays, also if the vehicle moves again, until the release */
    SimVehicle_SetSensors(2.0f, 0.0f);
    for (i = 0U; i < 5U; i++)
    {
        (void)run_command(1.0f, 0.5f, 0.0f);
        CHECK(brake_is_held() == TRUE, "Brake released because the vehicle moves");
    }
    SimVehicle.Release = TRUE;
    (void)run_command(1.0f, 0.5f, 0.0f);
    CHECK(passed_on(1.0f, 0.5f) == TRUE, "Brake held after the release");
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

static int test_state_bits(void)
{
    float32 angle;
    uint32  i;

    SimCore_Record(&fault_pairs, SSM_Init);
    CHECK(fault_pairs.Count == 16U, "Size of the state");

    /* 7. Every bit of the state in normal operation: the stop begins in the next cycle, from
     *    the last angle */
    for (fault_bit = 0U; fault_bit < SimCore_BitCount(&fault_pairs); fault_bit++)
    {
        start_driving(10.0f, 0.8f);
        (void)run_command(3.0f, 1.0f, 0.0f);
        clear_event(DEM_EVENT_DATA_CORRUPTED);
        clear_event(DEM_EVENT_SAFE_STATE_ENTRY);
        flip_bit();
        (void)run_command(3.0f, 1.0f, 0.0f);
        CHECK(stop_command_is(3.0f, 0U) == TRUE, "Flipped bit in normal operation");
        CHECK(event_failed(DEM_EVENT_DATA_CORRUPTED) == TRUE, "Flipped bit not recorded");
        CHECK(event_failed(DEM_EVENT_SAFE_STATE_ENTRY) == TRUE, "Beginning of the stop not recorded");
    }

    /* 8. During the stop: without its state (12 bytes) it begins again from the last angle. The
     *    last angle (4 bytes) is not needed for a stop that has begun */
    for (fault_bit = 0U; fault_bit < SimCore_BitCount(&fault_pairs); fault_bit++)
    {
        start_driving(10.0f, 0.8f);
        (void)run_command(6.0f, 0.0f, 0.0f);
        for (i = 0U; i <= 5U; i++) { (void)run_command(6.0f, 0.0f, 1.0f); }
        angle = SimVehicle.Command.CommandedSteerAngle_deg;
        CHECK(angle < 5.9f, "No steering return");
        flip_bit();
        (void)run_command(6.0f, 0.0f, 1.0f);
        CHECK(((fault_bit < 192U) ? stop_command_is(angle, 0U) : stop_command_is(6.0f, 6U)) == TRUE,
              "Flipped bit during the stop");
    }
    return PASS;
}

static ArbitrationResultType stored_result;
static VehicleStateType      stored_vehicle;

static void write_result(void)  { (void)Rte_Write_SafetyArbitrator_ArbitrationResult_Data(&stored_result); }
static void write_vehicle(void) { (void)Rte_Write_VehicleDynamics_VehicleState_Data(&stored_vehicle); }
static void write_mode(void)    { (void)Rte_Switch_SafetyArbitrator_SafetyMode_Mode(RTE_MODE_SafetyMode_NORMAL); }

static int test_port_bits(void)
{
    /* The ports that the component reads: number of bytes with the update flag, how many of
     * them start the stop, and how many are recorded as corrupted data. The flag behind the
     * state of the vehicle belongs to the arbitrator */
    static const struct { void (*Write)(void); uint32 Bytes; uint32 Stops; uint32 Records; } port[3] = {
        { write_result, 17U, 17U, 16U }, { write_vehicle, 25U, 24U, 24U }, { write_mode, 1U, 1U, 0U } };
    uint32 i;

    /* 9. Every bit of these ports, after the writer and before the component */
    for (i = 0U; i < 3U; i++)
    {
        SimCore_Record(&fault_pairs, port[i].Write);
        CHECK(fault_pairs.Count == port[i].Bytes, "Size of a port");
        for (fault_bit = 0U; fault_bit < SimCore_BitCount(&fault_pairs); fault_bit++)
        {
            const boolean stops   = (fault_bit < (port[i].Stops * 16U)) ? TRUE : FALSE;
            const boolean records = (fault_bit < (port[i].Records * 16U)) ? TRUE : FALSE;

            start_driving(10.0f, 0.8f);
            (void)run_command(3.0f, 1.0f, 0.0f);
            clear_event(DEM_EVENT_DATA_CORRUPTED);
            send_command(3.0f, 1.0f, 0.0f);
            run_components(4U, flip_bit);
            CHECK(((stops == TRUE) ? stop_command_is(3.0f, 0U) : passed_on(3.0f, 1.0f)) == TRUE, "Flipped bit in a port");
            CHECK(event_failed(DEM_EVENT_DATA_CORRUPTED) == records, "Record of a flipped bit in a port");
        }
    }
    return PASS;
}

int test_safe_state(void)
{
    if (test_start() != PASS)      { return FAIL; }
    if (test_triggers() != PASS)   { return FAIL; }
    if (test_stop() != PASS)       { return FAIL; }
    if (test_standstill() != PASS) { return FAIL; }
    if (test_state_bits() != PASS) { return FAIL; }
    if (test_port_bits() != PASS)  { return FAIL; }

    printf("PASS: Safe state manager (start, triggers, stop, standstill, flipped bits)\n");
    return PASS;
}

/*=====================================================================================
 * No test: values of the figures in docs/img as CSV files, see tools/plot_results.py
 *====================================================================================*/
static FILE *open_trace(const char *Folder, const char *Name)
{
    char  path[512];
    FILE *file = NULL;

    if (snprintf(path, sizeof(path), "%s/%s", Folder, Name) < (int)sizeof(path))
    {
        const int handle = open(path, O_WRONLY | O_CREAT | O_TRUNC, S_IRUSR | S_IWUSR);

        if (handle >= 0)
        {
            file = fdopen(handle, "w");
            if (file == NULL) { (void)close(handle); }
        }
    }
    return file;
}

/* Largest steering angle that reaches the actuators, over speed and friction */
static int write_envelope(const char *Folder)
{
    static const float32 friction[3] = { 0.8f, 0.4f, 0.1f };
    FILE  *file = open_trace(Folder, "envelope.csv");
    uint32 i;
    uint32 k;

    if (file == NULL) { return FAIL; }
    fprintf(file, "friction,speed_mps,angle_deg\n");
    for (k = 0U; k < 3U; k++)
    {
        for (i = 10U; i <= 80U; i++)
        {
            start_driving((float32)i * 0.5f, friction[k]);
            (void)run_command(36.0f, 0.0f, 0.0f);
            fprintf(file, "%.1f,%.1f,%.4f\n", (double)friction[k], (double)i * 0.5,
                    (double)SimVehicle.Command.CommandedSteerAngle_deg);
        }
    }
    return (fclose(file) == 0) ? PASS : FAIL;
}

/* A steering request that jumps from 2 to 12 deg at 15 m/s on a dry road */
static int write_response(const char *Folder)
{
    FILE  *file = open_trace(Folder, "response.csv");
    uint32 i;

    if (file == NULL) { return FAIL; }
    fprintf(file, "time_ms,requested_deg,passed_on_deg,acceleration_mps2\n");
    start_driving(15.0f, 0.8f);
    for (i = 0U; i < 100U; i++)
    {
        const float32 request = (i < 20U) ? 2.0f : 12.0f;

        (void)run_command(request, 0.0f, 0.0f);
        fprintf(file, "%u,%.1f,%.4f,%.4f\n", (unsigned)(i * 10U), (double)request,
                (double)SimVehicle.Command.CommandedSteerAngle_deg,
                (double)SimVehicle.Command.CommandedAcceleration_mps2);
    }
    return (fclose(file) == 0) ? PASS : FAIL;
}

int write_traces(const char *Folder)
{
    return ((write_envelope(Folder) == PASS) && (write_response(Folder) == PASS)) ? PASS : FAIL;
}
