/**
 * =====================================================================================
 * @file        test_wdgm.c
 * @brief       Unit tests of the watchdog manager: alive supervision, deadlines of the
 *              components and of the whole chain, order of the checkpoints, flipped bits of
 *              its state, and the hardware watchdog.
 * @project     Autonomous Safety-Supervisor Gateway (SEooC)
 * @standards   ISO 26262-6 (unit verification)
 * @author      norxs-lab
 * @copyright   (c) 2026 norxs Technology LLC. All rights reserved.
 *              Contact: contact@norxs.com | https://www.norxs.com/
 * @license     SPDX-License-Identifier: LicenseRef-norxs-RI-1.0
 * =====================================================================================
 */

#include "test_support.h"
#include "WdgM.h"
#include "sim_core.h"
#include "sim_swt.h"

/*=====================================================================================
 * Checkpoints of a cycle in the right order
 *====================================================================================*/
#define CHECKPOINTS     (11U)
#define ENTITIES        (4U)

static const struct { WdgM_SupervisedEntityIdType Entity; WdgM_CheckpointIdType Checkpoint; } chain[CHECKPOINTS] = {
    { WDGM_SE_IPC_HANDLER,       WDGM_CP_IPC_RX },
    { WDGM_SE_IPC_HANDLER,       WDGM_CP_IPC_TX },
    { WDGM_SE_VEHICLE_DYNAMICS,  WDGM_CP_VD_ENTRY },
    { WDGM_SE_VEHICLE_DYNAMICS,  WDGM_CP_VD_SENSOR_FUSION },
    { WDGM_SE_VEHICLE_DYNAMICS,  WDGM_CP_VD_EXIT },
    { WDGM_SE_SAFETY_ARBITRATOR, WDGM_CP_SA_ENTRY },
    { WDGM_SE_SAFETY_ARBITRATOR, WDGM_CP_SA_ENVELOPE_CHECK },
    { WDGM_SE_SAFETY_ARBITRATOR, WDGM_CP_SA_EXIT },
    { WDGM_SE_SAFE_STATE_MGR,    WDGM_CP_SSM_ENTRY },
    { WDGM_SE_SAFE_STATE_MGR,    WDGM_CP_SSM_INTERPOLATION },
    { WDGM_SE_SAFE_STATE_MGR,    WDGM_CP_SSM_EXIT } };

/* First and last checkpoint of each entity, and its longest time */
static const struct { uint32 Entry; uint32 Exit; uint32 Limit_ms; } entities[ENTITIES] = {
    { 0U, 1U, 3U }, { 2U, 4U, 5U }, { 5U, 7U, 8U }, { 8U, 10U, 9U } };

static void reach(uint32 Number)
{
    (void)WdgM_CheckpointReached(chain[Number].Entity, chain[Number].Checkpoint);
}

static void reach_from_to(uint32 First, uint32 Last)
{
    uint32 i;

    for (i = First; i <= Last; i++) { reach(i); }
}

/* Two calls of the main function are one supervision window */
static void end_window(void)
{
    WdgM_MainFunction();
    WdgM_MainFunction();
}

static void good_window(void)
{
    reach_from_to(0U, CHECKPOINTS - 1U);
    end_window();
}

/* Device after the reset. The hardware watchdog is not locked */
static Std_ReturnType start_supervision(void)
{
    SimSwt_Start(0U, 0U);
    clear_event(DEM_EVENT_WDGM_ALIVE_SUPERVISION_FAIL);
    clear_event(DEM_EVENT_WDGM_DEADLINE_FAIL);
    clear_event(DEM_EVENT_WDGM_LOGICAL_FAIL);
    clear_event(DEM_EVENT_DATA_CORRUPTED);
    return WdgM_Init();
}

static WdgM_GlobalStatusType global_status(void)
{
    WdgM_GlobalStatusType status = 0xEEU;

    (void)WdgM_GetGlobalStatus(&status);
    return status;
}

static WdgM_LocalStatusType local_status(uint32 Entity)
{
    WdgM_LocalStatusType status = 0xEEU;

    (void)WdgM_GetLocalStatus(chain[entities[Entity].Entry].Entity, &status);
    return status;
}

/* One entity has this status, the others are OK */
static boolean only_entity_is(uint32 Entity, WdgM_LocalStatusType Status)
{
    boolean result = TRUE;
    uint32  i;

    for (i = 0U; i < ENTITIES; i++)
    {
        if (local_status(i) != ((i == Entity) ? Status : WDGM_LOCAL_STATUS_OK)) { result = FALSE; }
    }
    return result;
}

/* A failure that good windows do not hide: no service any more, and the reset comes */
static boolean failure_is_final(WdgM_GlobalStatusType Status)
{
    const uint32 services = SimSwt.Services;
    boolean      result   = TRUE;
    uint32       i;

    for (i = 0U; i < 3U; i++)
    {
        good_window();
        if (global_status() != Status) { result = FALSE; }
    }
    return ((result == TRUE) && (SimSwt.Services == services)) ? TRUE : FALSE;
}

/*=====================================================================================
 * Interface and alive supervision
 *====================================================================================*/
static int test_before_init(void)
{
    static SimCore_PairsType state;
    WdgM_LocalStatusType status = WDGM_LOCAL_STATUS_FAILED;
    uint32 i;

    SimCore_Record(&state, WdgM_MainFunction);
    SimCore_Forget(&state);
    SimSwt_Start(0U, 0U);

    /* 1. Before the initialization the supervision has failed, and the hardware watchdog is
     *    not serviced */
    CHECK(global_status() == WDGM_GLOBAL_STATUS_EXPIRED, "Status before the initialization");
    for (i = 0U; i < ENTITIES; i++) { CHECK(local_status(i) == WDGM_LOCAL_STATUS_EXPIRED, "Status before the initialization"); }
    good_window();
    good_window();
    CHECK(global_status() == WDGM_GLOBAL_STATUS_EXPIRED, "Good windows replace the initialization");
    CHECK(SimSwt.Services == 0U, "Hardware watchdog serviced before the initialization");

    /* 2. Nothing is written for wrong parameters */
    CHECK(WdgM_GetGlobalStatus(NULL_PTR) == E_NOT_OK, "GetGlobalStatus accepted NULL");
    CHECK(WdgM_GetLocalStatus(WDGM_SE_IPC_HANDLER, NULL_PTR) == E_NOT_OK, "GetLocalStatus accepted NULL");
    CHECK(WdgM_GetLocalStatus(0x7777U, &status) == E_NOT_OK, "GetLocalStatus accepted an unknown entity");
    CHECK(status == WDGM_LOCAL_STATUS_FAILED, "Status written for an unknown entity");
    return PASS;
}

static int test_alive(void)
{
    uint32 services;
    uint32 i;
    uint32 k;

    /* 3. Healthy operation */
    CHECK(start_supervision() == E_OK, "WdgM_Init");
    CHECK(global_status() == WDGM_GLOBAL_STATUS_OK, "Status after the initialization");
    for (i = 0U; i < 20U; i++)
    {
        good_window();
        CHECK(only_entity_is(ENTITIES, WDGM_LOCAL_STATUS_OK) == TRUE, "Healthy entity not OK");
        CHECK(global_status() == WDGM_GLOBAL_STATUS_OK, "Global status in healthy operation");
    }
    CHECK(SimSwt.Services == 41U, "Service in healthy operation");

    /* 4. A window without a checkpoint. The status is not final: a good window follows, and the
     *    hardware watchdog is serviced again */
    services = SimSwt.Services;
    WdgM_MainFunction();
    CHECK(global_status() == WDGM_GLOBAL_STATUS_OK, "Failure before the end of the window");
    WdgM_MainFunction();
    CHECK(global_status() == WDGM_GLOBAL_STATUS_FAILED, "Missing checkpoints not found");
    for (i = 0U; i < ENTITIES; i++) { CHECK(local_status(i) == WDGM_LOCAL_STATUS_FAILED, "Missing checkpoints not found"); }
    CHECK(event_failed(DEM_EVENT_WDGM_ALIVE_SUPERVISION_FAIL) == TRUE, "Missing checkpoints not recorded");
    CHECK(SimSwt.Services == (services + 1U), "Service after a failure");
    good_window();
    CHECK(global_status() == WDGM_GLOBAL_STATUS_OK, "Good window after a failure");
    CHECK(SimSwt.Services == (services + 2U), "Service after the good window");

    /* 5. An entity that runs twice in a window: one entity after the other */
    for (i = 0U; i < ENTITIES; i++)
    {
        CHECK(start_supervision() == E_OK, "WdgM_Init");
        for (k = 0U; k < ENTITIES; k++)
        {
            reach_from_to(entities[k].Entry, entities[k].Exit);
            if (k == i) { reach_from_to(entities[k].Entry, entities[k].Exit); }
        }
        end_window();
        CHECK(global_status() == WDGM_GLOBAL_STATUS_FAILED, "Second run in a window not found");
        /* The order of the checkpoints is wrong too, so the status is final */
        CHECK(only_entity_is(i, WDGM_LOCAL_STATUS_EXPIRED) == TRUE, "Second run counted for another entity");
        CHECK(event_failed(DEM_EVENT_WDGM_ALIVE_SUPERVISION_FAIL) == FALSE, "Event of an entity that has expired");
    }

    /* 5b. Two complete cycles in a window: the order is right, the number is not */
    CHECK(start_supervision() == E_OK, "WdgM_Init");
    reach_from_to(0U, CHECKPOINTS - 1U);
    good_window();
    CHECK(global_status() == WDGM_GLOBAL_STATUS_FAILED, "Second cycle in a window not found");
    CHECK(local_status(0U) == WDGM_LOCAL_STATUS_FAILED, "Second cycle in a window not found");
    CHECK(event_failed(DEM_EVENT_WDGM_LOGICAL_FAIL) == FALSE, "Order of two cycles");
    return PASS;
}

/*=====================================================================================
 * Deadlines
 *====================================================================================*/
static int test_deadlines(void)
{
    uint32 i;
    uint32 k;

    /* 6. After the entry of an entity each of its checkpoints may come at the limit. One
     *    millisecond more is a missed deadline, and it is noticed at this checkpoint, without
     *    the main function. The time runs over the end of the 32-bit tick */
    for (i = 0U; i < (2U * CHECKPOINTS); i++)
    {
        const uint32  number = i / 2U;
        const boolean late   = ((i % 2U) == 1U) ? TRUE : FALSE;
        uint32        entity;

        for (entity = 0U; number > entities[entity].Exit; entity++) { }
        if (number != entities[entity].Entry)
        {
            CHECK(start_supervision() == E_OK, "WdgM_Init");
            Os_TickMs = 0xFFFFFFFEU;
            reach_from_to(0U, number - 1U);
            Os_TickMs += entities[entity].Limit_ms + ((late == TRUE) ? 1U : 0U);
            reach(number);
            CHECK(global_status() == ((late == TRUE) ? WDGM_GLOBAL_STATUS_FAILED : WDGM_GLOBAL_STATUS_OK),
                  "Status after a deadline");
            if (number < (CHECKPOINTS - 1U)) { reach_from_to(number + 1U, CHECKPOINTS - 1U); }
            CHECK(only_entity_is(entity, (late == TRUE) ? WDGM_LOCAL_STATUS_EXPIRED : WDGM_LOCAL_STATUS_OK) == TRUE, "Deadline");
            CHECK(event_failed(DEM_EVENT_WDGM_DEADLINE_FAIL) == late, "Event of the deadline");
            CHECK((late == FALSE) || (failure_is_final(WDGM_GLOBAL_STATUS_FAILED) == TRUE),
                  "Missed deadline hidden by good windows");
            CHECK(event_failed(DEM_EVENT_WDGM_LOGICAL_FAIL) == FALSE, "Order of the checkpoints");
        }
    }

    /* 7. The whole chain has 9 ms, although every entity is inside its own limit */
    for (i = 0U; i < 2U; i++)
    {
        CHECK(start_supervision() == E_OK, "WdgM_Init");
        for (k = 0U; k < CHECKPOINTS; k++)
        {
            if ((k == 1U) || (k == 4U) || (k == 7U)) { Os_TickMs += 3U; }
            if (k == 8U)                             { Os_TickMs += i; }
            reach(k);
        }
        CHECK(only_entity_is(3U, (i == 1U) ? WDGM_LOCAL_STATUS_EXPIRED : WDGM_LOCAL_STATUS_OK) == TRUE, "Deadline of the chain");
    }

    /* 7b. The time between two cycles does not count */
    CHECK(start_supervision() == E_OK, "WdgM_Init");
    for (i = 0U; i < 5U; i++)
    {
        good_window();
        Os_TickMs += 100U;
    }
    CHECK(global_status() == WDGM_GLOBAL_STATUS_OK, "Time between the cycles counted");
    return PASS;
}

/*=====================================================================================
 * Program flow
 *====================================================================================*/
static int test_program_flow(void)
{
    uint32 last;
    uint32 next;
    uint32 entity;

    /* 8. After every checkpoint each of the eleven, the same one included: only the next one of
     *    the chain is right. The entity that reports the wrong one fails, and it is final */
    for (last = 0U; last < CHECKPOINTS; last++)
    {
        for (next = 0U; next < CHECKPOINTS; next++)
        {
            const boolean right = (next == ((last + 1U) % CHECKPOINTS)) ? TRUE : FALSE;

            CHECK(start_supervision() == E_OK, "WdgM_Init");
            reach_from_to(0U, last);
            CHECK(global_status() == WDGM_GLOBAL_STATUS_OK, "Right order refused");
            reach(next);
            for (entity = 0U; next > entities[entity].Exit; entity++) { }
            CHECK(only_entity_is(entity, (right == TRUE) ? WDGM_LOCAL_STATUS_OK : WDGM_LOCAL_STATUS_EXPIRED) == TRUE,
                  "Order of two checkpoints");
            CHECK(global_status() == ((right == TRUE) ? WDGM_GLOBAL_STATUS_OK : WDGM_GLOBAL_STATUS_FAILED),
                  "Status after a wrong order");
            CHECK(event_failed(DEM_EVENT_WDGM_LOGICAL_FAIL) != right, "Event of the order");

            /* The supervision goes on from the reported checkpoint: no other entity fails */
            if (next < (CHECKPOINTS - 1U)) { reach_from_to(next + 1U, CHECKPOINTS - 1U); }
            CHECK(only_entity_is(entity, (right == TRUE) ? WDGM_LOCAL_STATUS_OK : WDGM_LOCAL_STATUS_EXPIRED) == TRUE,
                  "One fault reported for two entities");
            CHECK((right == TRUE) || (failure_is_final(WDGM_GLOBAL_STATUS_FAILED) == TRUE), "Wrong order hidden by good windows");
        }
    }

    /* 9. The first cycle has to start with the first checkpoint */
    CHECK(start_supervision() == E_OK, "WdgM_Init");
    reach(2U);
    CHECK(only_entity_is(1U, WDGM_LOCAL_STATUS_EXPIRED) == TRUE, "First checkpoint left out");

    /* 10. A checkpoint of another entity, or an unknown number, is refused and has no effect */
    CHECK(start_supervision() == E_OK, "WdgM_Init");
    for (next = 0U; next < CHECKPOINTS; next++)
    {
        for (entity = 0U; entity < ENTITIES; entity++)
        {
            const WdgM_SupervisedEntityIdType id = chain[entities[entity].Entry].Entity;

            CHECK((id == chain[next].Entity) || (WdgM_CheckpointReached(id, chain[next].Checkpoint) == E_NOT_OK),
                  "Checkpoint of another entity accepted");
        }
        CHECK(WdgM_CheckpointReached(0x7777U, chain[next].Checkpoint) == E_NOT_OK, "Unknown entity accepted");
        CHECK(WdgM_CheckpointReached(chain[next].Entity, 0x7777U) == E_NOT_OK, "Unknown checkpoint accepted");
        CHECK(WdgM_CheckpointReached(chain[next].Entity, chain[next].Checkpoint) == E_OK, "Checkpoint refused");
    }
    end_window();
    CHECK(global_status() == WDGM_GLOBAL_STATUS_OK, "Refused checkpoint counted");
    return PASS;
}

/*=====================================================================================
 * State of the module
 *====================================================================================*/
static int test_state(void)
{
    static SimCore_PairsType state;
    uint32 bit;

    /* 11. Every flipped bit in the state is final like a missed deadline, wherever it is */
    CHECK(start_supervision() == E_OK, "WdgM_Init");
    SimCore_Record(&state, WdgM_MainFunction);
    CHECK((state.Count == 64U) && (SimCore.Errors == 0U), "Size of the state");
    for (bit = 0U; bit < SimCore_BitCount(&state); bit++)
    {
        CHECK(start_supervision() == E_OK, "WdgM_Init");
        good_window();
        SimCore_FlipBit(&state, bit);
        CHECK(global_status() == WDGM_GLOBAL_STATUS_EXPIRED, "Flipped bit in the state not found");
        CHECK(event_failed(DEM_EVENT_DATA_CORRUPTED) == TRUE, "Flipped bit not recorded");
        CHECK(failure_is_final(WDGM_GLOBAL_STATUS_EXPIRED) == TRUE, "Flipped bit hidden by good windows");
    }

    /* 12. A requested reset is final. The state is stored completely, so the request works after
     *     a flipped bit as well */
    CHECK(start_supervision() == E_OK, "WdgM_Init");
    good_window();
    SimCore_FlipBit(&state, 0U);
    WdgM_PerformReset();
    clear_event(DEM_EVENT_DATA_CORRUPTED);
    CHECK(global_status() == WDGM_GLOBAL_STATUS_EXPIRED, "Requested reset");
    CHECK(event_failed(DEM_EVENT_DATA_CORRUPTED) == FALSE, "State after the request is not complete");
    CHECK(failure_is_final(WDGM_GLOBAL_STATUS_EXPIRED) == TRUE, "Requested reset taken back");
    return PASS;
}

/*=====================================================================================
 * Hardware watchdog
 *====================================================================================*/

/* WdgM_Init() accepts or refuses this SWT, without a write to a locked register */
static boolean swt_accepted(uint32 Control, uint32 Timeout, Std_ReturnType Expected)
{
    SimSwt_Start(Control, Timeout);
    SimSwt.Counter = 1U;
    return ((WdgM_Init() == Expected) && (SimSwt.Errors == 0U)) ? TRUE : FALSE;
}

/* The SWT of the device: started with 50 ms and locked, serviced while all entities are
 * healthy, and a reset 50 ms after the last service */
static int test_hardware_watchdog(void)
{
    static const uint32 unwanted[5] = { SIM_SWT_STP, SIM_SWT_ITR, SIM_SWT_WND, SIM_SWT_SMD_1, SIM_SWT_SMD_2 };
    const uint32 kept    = SIM_SWT_MAP | SIM_SWT_RIA | SIM_SWT_FRZ;
    const uint32 running = SIM_SWT_WEN | SIM_SWT_HLK;
    uint32 time_ms;
    uint32 i;

    /* 13. Left unlocked by the boot firmware: bits that delay the reset or change the service
     *     sequence are cleared, the others stay. The setting is locked */
    SimSwt_Start(kept | SIM_SWT_STP | SIM_SWT_ITR | SIM_SWT_WND | SIM_SWT_SMD_1 | SIM_SWT_SMD_2, 0x5FDC00U);
    CHECK(WdgM_Init() == E_OK, "Hardware watchdog not started");
    CHECK(SimSwt.Control == (kept | running), "Control register");
    CHECK(SimSwt.Timeout == SIM_SWT_50_MS, "Timeout is not 50 ms");
    CHECK(SimSwt.Counter == SIM_SWT_50_MS, "Counter does not start with 50 ms");

    /* 14. Already running with another timeout: the counter gets the new one */
    SimSwt_Start(SIM_SWT_WEN, 0x5FDC00U);
    SimSwt.Counter = 1U;
    CHECK(WdgM_Init() == E_OK, "Running watchdog not taken over");
    CHECK((SimSwt.Control == running) && (SimSwt.Timeout == SIM_SWT_50_MS), "Setting of a running watchdog");
    CHECK(SimSwt.Counter == SIM_SWT_50_MS, "Counter of a running watchdog");

    /* 15. Locked by the boot firmware: accepted only with the same setting, and not written */
    CHECK(swt_accepted(running, SIM_SWT_50_MS, E_OK), "Hard lock with the right setting refused");
    CHECK(SimSwt.Counter == SIM_SWT_50_MS, "Counter of a locked watchdog");
    CHECK(swt_accepted(SIM_SWT_WEN | SIM_SWT_SLK, SIM_SWT_50_MS, E_OK), "Soft lock with the right setting refused");
    CHECK(SimSwt.Control == (SIM_SWT_WEN | SIM_SWT_SLK), "Soft lock changed");
    CHECK(swt_accepted(SIM_SWT_HLK, SIM_SWT_50_MS, E_NOT_OK), "Watchdog that does not run accepted");
    CHECK(swt_accepted(running, SIM_SWT_50_MS + 1U, E_NOT_OK), "Longer timeout accepted");
    CHECK(swt_accepted(running, SIM_SWT_50_MS - 1U, E_NOT_OK), "Shorter timeout accepted");
    for (i = 0U; i < 5U; i++)
    {
        CHECK(swt_accepted(running | unwanted[i], SIM_SWT_50_MS, E_NOT_OK), "Setting that delays the reset accepted");
    }

    /* 16. One minute of healthy operation: a service every 5 ms and no reset */
    CHECK(start_supervision() == E_OK, "Hardware watchdog not started");
    for (i = 0U; i < 6000U; i++)
    {
        reach_from_to(0U, CHECKPOINTS - 1U);
        SimSwt_Advance(5U);
        WdgM_MainFunction();
        SimSwt_Advance(5U);
        WdgM_MainFunction();
    }
    CHECK((SimSwt.Resets == 0U) && (SimSwt.Services == 12001U), "Service in healthy operation");

    /* 17. No checkpoint any more: noticed 10 ms later, last service 5 ms before, reset 50 ms
     *     after it */
    for (time_ms = 1U; (time_ms <= 200U) && (SimSwt.Resets == 0U); time_ms++)
    {
        SimSwt_Advance(1U);
        if ((time_ms % 5U) == 0U) { WdgM_MainFunction(); }
    }
    CHECK((SimSwt.Resets == 1U) && (time_ms == 56U), "Reset after a failed supervision");

    /* 18. A requested reset comes 50 ms after the last service, although all is healthy */
    CHECK(start_supervision() == E_OK, "Hardware watchdog not started");
    WdgM_PerformReset();
    for (time_ms = 1U; (time_ms <= 200U) && (SimSwt.Resets == 0U); time_ms++)
    {
        SimSwt_Advance(1U);
        if ((time_ms % 10U) == 0U) { reach_from_to(0U, CHECKPOINTS - 1U); }
        if ((time_ms % 5U) == 0U)  { WdgM_MainFunction(); }
    }
    CHECK((SimSwt.Resets == 1U) && (time_ms == 51U), "Requested reset");
    CHECK(SimSwt.Errors == 0U, "Wrong access to the hardware watchdog");
    return PASS;
}

int test_wdgm(void)
{
    SimCore_Start();
    if (test_before_init() != PASS)       { return FAIL; }
    if (test_alive() != PASS)             { return FAIL; }
    if (test_deadlines() != PASS)         { return FAIL; }
    if (test_program_flow() != PASS)      { return FAIL; }
    if (test_state() != PASS)             { return FAIL; }
    if (test_hardware_watchdog() != PASS) { return FAIL; }

    printf("PASS: WdgM (alive, deadline, program flow, flipped bits, hardware watchdog)\n");
    return PASS;
}
