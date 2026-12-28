/**
 * =====================================================================================
 * @file        test_scheduler.c
 * @brief       Unit tests of the scheduler: start sequence, periods and order of the tasks,
 *              lost activations, wrap of the tick, and flipped bits in its variables.
 * @project     Autonomous Safety-Supervisor Gateway (SEooC)
 * @standards   ISO 26262-6 (unit verification)
 * @author      norxs-lab
 * @copyright   (c) 2026 norxs Technology LLC. All rights reserved.
 *              Contact: contact@norxs.com | https://www.norxs.com/
 * @license     SPDX-License-Identifier: LicenseRef-norxs-RI-1.0
 * =====================================================================================
 */

#include "test_support.h"
#include "Os.h"
#include "sim_core.h"
#include "sim_swt.h"
#include "sim_vehicle.h"

/*=====================================================================================
 * Start sequence
 *====================================================================================*/

/* After a refused start no task runs. Returns the time until the hardware watchdog resets the
 * device, 1000 if it does not */
static uint32 time_to_reset(void)
{
    uint32 time_ms = 0U;

    while ((SimSwt.Resets == 0U) && (time_ms < 1000U))
    {
        SimSwt_Advance(1U);
        time_ms++;
    }
    return time_ms;
}

static int test_start(void)
{
    /* 1. The start ends with a complete time of the hardware watchdog. No command is written
     *    before the first cycle; it comes after 10 ms and belongs to the safe state */
    CHECK(start_device(20.0f) == E_OK, "Start refused");
    CHECK(SimSwt.Services == 1U, "Services of the hardware watchdog during the start");
    CHECK(SimVehicle.Commands == 0U, "Command during the start");
    run_cycle();
    CHECK(SimVehicle.Commands == 1U, "First command");
    CHECK(SimVehicle.Command.SafeStateActive == TRUE, "Driving command without a release");

    /* 2. The MPU cannot be set, and the self-test finds a fault: the hardware watchdog resets
     *    the device. The event has the number of the fault */
    reset_device(20.0f);
    SimCore.Mpu = E_NOT_OK;
    CHECK(Os_Start() == E_NOT_OK, "Start without the MPU");
    CHECK(event_failed(DEM_EVENT_SBST_FAILURE) == TRUE, "Event of the refused start");
    CHECK(time_to_reset() == 50U, "No reset after a start without the MPU");
    clear_event(DEM_EVENT_SBST_FAILURE);

    reset_device(20.0f);
    SimCore.Cpacr = 0U;
    CHECK(Os_Start() == E_NOT_OK, "Start after a failed self-test");
    CHECK(event_failed(DEM_EVENT_SBST_FAILURE) == TRUE, "Event of the refused start");
    CHECK(time_to_reset() == 50U, "No reset after a failed self-test");
    clear_event(DEM_EVENT_SBST_FAILURE);

    /* 3. The hardware watchdog is locked in a setting that does not reset the device in time.
     *    Nothing else is started then: no command comes, and the actuators notice that */
    reset_device(20.0f);
    SimSwt_Start(SIM_SWT_WEN | SIM_SWT_HLK, 10U * SIM_SWT_50_MS);
    CHECK(Os_Start() == E_NOT_OK, "Start without the hardware watchdog");
    CHECK(event_failed(DEM_EVENT_SBST_FAILURE) == TRUE, "Event of the refused start");
    CHECK(SimSwt.Services == 0U, "Service of a hardware watchdog with a wrong setting");
    CHECK(SimVehicle.Cycles == 0U, "Cycle after a refused start");
    clear_event(DEM_EVENT_SBST_FAILURE);
    return PASS;
}

/*=====================================================================================
 * Periods and order
 *====================================================================================*/

/* Runs the device for a second and compares the number of activations. Between two cycles there
 * are always 10 ms */
static boolean second_is_regular(void)
{
    const uint32 cycles   = SimVehicle.Cycles;
    const uint32 services = SimSwt.Services;
    boolean      regular  = TRUE;
    uint32       i;

    for (i = 1U; i <= 1000U; i++)
    {
        run_millisecond();
        if ((SimVehicle.Cycles - cycles) != (i / 10U))  { regular = FALSE; }
        if ((SimSwt.Services - services) != (i / 5U))   { regular = FALSE; }
    }
    return regular;
}

static int test_periods(void)
{
    uint32 i;

    /* 4. Safety chain every 10 ms, watchdog manager every 5 ms, from the first period on. The
     *    chain comes before the watchdog manager: the first window ends with a cycle in it */
    clear_event(DEM_EVENT_OS_TASK_OVERRUN);
    clear_event(DEM_EVENT_WDGM_ALIVE_SUPERVISION_FAIL);
    clear_event(DEM_EVENT_SAFE_STATE_TIMEOUT);
    (void)start_device(20.0f);
    CHECK(second_is_regular() == TRUE, "Periods in the first second");
    CHECK(event_failed(DEM_EVENT_WDGM_ALIVE_SUPERVISION_FAIL) == FALSE, "Watchdog manager before the safety chain");

    /* 5. Diagnostics every 100 ms: the time in the safe state is above its limit of 100 periods
     *    with the 101st run */
    for (i = 1000U; i < 10099U; i++) { run_millisecond(); }
    CHECK(event_failed(DEM_EVENT_SAFE_STATE_TIMEOUT) == FALSE, "Diagnostics too often");
    run_millisecond();
    CHECK(event_failed(DEM_EVENT_SAFE_STATE_TIMEOUT) == TRUE, "Diagnostics too seldom");
    clear_event(DEM_EVENT_SAFE_STATE_TIMEOUT);

    /* 6. The tick goes from its largest value to zero, 500 ms after the start */
    (void)start_device(20.0f);
    Os_TickMs         = 0U - 500U;
    Os_TickMs_Inverse = ~Os_TickMs;
    for (i = 0U; i < TASKS; i++)
    {
        Os_Release[i]         += Os_TickMs;
        Os_Release_Inverse[i]  = ~Os_Release[i];
    }
    CHECK(second_is_regular() == TRUE, "Periods across the wrap of the tick");
    CHECK(Os_GetTickMs() == 500U, "Tick after the wrap");
    CHECK(event_failed(DEM_EVENT_OS_TASK_OVERRUN) == FALSE, "Lost activation in regular operation");
    CHECK(SimSwt.Resets == 0U, "Reset in regular operation");
    return PASS;
}

/*=====================================================================================
 * Lost activations
 *====================================================================================*/

/* The tasks do not run for this time */
static void block(uint32 Milliseconds)
{
    uint32 i;

    for (i = 0U; i < Milliseconds; i++)
    {
        SimSwt_Advance(1U);
        SimCore_RaiseInterrupt(Os_IncrementTick);
    }
    Os_RunDueTasks();
}

static int test_lost_activations(void)
{
    uint32 cycles;

    /* 7. A delay of 2 ms: the safety chain runs once, and then on its old grid. One lost
     *    activation of the watchdog manager is no failure */
    start_driving(20.0f, 0.8f);
    block(12U);
    CHECK(SimVehicle.Cycles == 2U, "Cycle after a delay");
    CHECK(event_failed(DEM_EVENT_OS_TASK_OVERRUN) == FALSE, "One lost activation reported as a failure");
    send_command(1.0f, 0.5f, 0.0f);
    for (cycles = 0U; cycles < 7U; cycles++) { run_millisecond(); }
    CHECK(SimVehicle.Cycles == 2U, "Cycle before its time");
    run_millisecond();
    CHECK(SimVehicle.Cycles == 3U, "Cycle not on the old grid");
    CHECK(SimVehicle.Command.CommandedSteerAngle_deg == 1.0f, "Command after a delay");
    CHECK(SimVehicle.Command.SafeStateActive == FALSE, "Safe state after a delay of 2 ms");

    /* 8. A delay of 15 ms: one cycle is lost and not run twice in a row. It is reported */
    start_driving(20.0f, 0.8f);
    block(25U);
    CHECK(SimVehicle.Cycles == 2U, "Lost cycle repeated");
    CHECK(event_failed(DEM_EVENT_OS_TASK_OVERRUN) == TRUE, "Lost activations not reported");
    clear_event(DEM_EVENT_OS_TASK_OVERRUN);
    for (cycles = 0U; cycles < 4U; cycles++) { run_millisecond(); }
    CHECK(SimVehicle.Cycles == 2U, "Cycle before its time");
    run_millisecond();
    CHECK(SimVehicle.Cycles == 3U, "Cycle not on the old grid");
    return PASS;
}

/*=====================================================================================
 * Flipped bits
 *====================================================================================*/

/* The flipped bit is found within a millisecond, and the hardware watchdog resets the device at
 * most 50 ms later. Until then there is a command every 10 ms, and it belongs to the safe state */
static boolean stops_until_reset(void)
{
    uint32  commands = SimVehicle.Commands;
    uint32  pause_ms = 0U;
    uint32  time_ms  = 0U;
    boolean right    = TRUE;

    while ((SimSwt.Resets == 0U) && (time_ms < 100U))
    {
        run_millisecond();
        time_ms++;
        pause_ms++;
        if (SimVehicle.Commands != commands)
        {
            commands = SimVehicle.Commands;
            pause_ms = 0U;
            if (SimVehicle.Command.SafeStateActive == FALSE) { right = FALSE; }
        }
        if (pause_ms >= 10U) { right = FALSE; }
    }
    return ((right == TRUE) && (time_ms <= 50U)) ? TRUE : FALSE;
}

static int test_time_bits(void)
{
    static volatile uint32 * const variable[2U + (2U * TASKS)] = {
        &Os_TickMs, &Os_Release[0], &Os_Release[1], &Os_Release[2],
        &Os_TickMs_Inverse, &Os_Release_Inverse[0], &Os_Release_Inverse[1], &Os_Release_Inverse[2] };
    uint32 phase;
    uint32 bit;
    uint32 i;

    /* 9. Every bit of the tick and of the next activations, in every millisecond of a cycle */
    for (phase = 0U; phase < 10U; phase++)
    {
        for (bit = 0U; bit < (32U * (2U + (2U * TASKS))); bit++)
        {
            start_driving(20.0f, 0.8f);
            send_command(1.0f, 0.5f, 0.0f);
            for (i = 0U; i < phase; i++) { run_millisecond(); }
            clear_event(DEM_EVENT_DATA_CORRUPTED);
            *variable[bit / 32U] ^= (1UL << (bit % 32U));
            CHECK(stops_until_reset() == TRUE, "No stop after a flipped bit in the time of the scheduler");
            CHECK(event_failed(DEM_EVENT_DATA_CORRUPTED) == TRUE, "Flipped bit not reported");
        }
    }
    clear_event(DEM_EVENT_DATA_CORRUPTED);
    return PASS;
}

static void flip_lock_bit(uint32 Bit)
{
    if (Bit < 32U) { Os_SuspendDepth ^= (1UL << Bit); }
    else           { Os_SavedPrimask ^= (1UL << (Bit - 32U)); }
}

static int test_lock_bits(void)
{
    uint32 phase;
    uint32 bit;
    uint32 i;

    /* 10. Every bit of the lock between two tasks, in every millisecond of a cycle: no effect */
    start_driving(20.0f, 0.8f);
    for (phase = 0U; phase < 10U; phase++)
    {
        for (bit = 0U; bit < 64U; bit++)
        {
            send_command(1.0f, 0.5f, 0.0f);
            for (i = 0U; i < 10U; i++)
            {
                if (i == phase) { flip_lock_bit(bit); }
                run_millisecond();
            }
            CHECK(SimVehicle.Command.SafeStateActive == FALSE, "Flipped bit of the lock between two calls");
        }
    }
    CHECK(SimVehicle.Commands == 641U, "Lost cycle after a flipped bit of the lock");

    /* 11. The same during the lock. After a flipped bit of the counter, or of the only bit of the
     *     register, the interrupts stay disabled, and the hardware watchdog resets the device */
    for (bit = 0U; bit < 64U; bit++)
    {
        const boolean disabled = (bit <= 32U) ? TRUE : FALSE;

        start_driving(20.0f, 0.8f);
        SuspendAllInterrupts();
        flip_lock_bit(bit);
        ResumeAllInterrupts();
        for (i = 0U; i < 50U; i++) { run_millisecond(); }
        CHECK(SimSwt.Resets == ((disabled == TRUE) ? 1U : 0U), "Reset after a flipped bit during the lock");
        CHECK(SimVehicle.Cycles == ((disabled == TRUE) ? 1U : 6U), "Cycles after a flipped bit during the lock");
    }
    return PASS;
}

int test_scheduler(void)
{
    if (test_start() != PASS)            { return FAIL; }
    if (test_periods() != PASS)          { return FAIL; }
    if (test_lost_activations() != PASS) { return FAIL; }
    if (test_time_bits() != PASS)        { return FAIL; }
    if (test_lock_bits() != PASS)        { return FAIL; }

    printf("PASS: Scheduler (start, periods, lost activations, wrap of the tick, flipped bits)\n");
    return PASS;
}
