/**
 * =====================================================================================
 * @file        test_dem.c
 * @brief       Diagnostic events: debouncing, all bits of the status byte, freeze frames.
 * @project     Autonomous Safety-Supervisor Gateway (SEooC)
 * @standards   ISO 26262-6 (unit verification)
 * @author      norxs-lab
 * @copyright   (c) 2026 norxs Technology LLC. All rights reserved.
 *              Contact: contact@norxs.com | https://www.norxs.com/
 * @license     SPDX-License-Identifier: LicenseRef-norxs-RI-1.0
 * =====================================================================================
 */

#include <string.h>
#include "test_support.h"

#define UDS_NOT_TESTED  (0x50U)  /* no result since the last clear and in this cycle       */
#define UDS_FAILED      (0x2FU)  /* failed now, in this cycle and since the last clear,
                                  * pending and confirmed                                  */
#define UDS_HEALED      (0x2EU)  /* the same without testFailed                            */
#define UDS_PASSED      (0x00U)  /* tested and never failed                                */

/* Status byte after a report. 0xFF, which the module never gives, if a call was refused */
static uint8 uds_after(Dem_EventIdType EventId, Dem_EventStatusType Report)
{
    uint8 uds = 0xFFU;

    if (Dem_SetEventStatus(EventId, Report) == E_OK)
    {
        (void)Dem_GetEventUdsStatus(EventId, &uds);
    }
    return uds;
}

static int test_dem_status(void)
{
    const Dem_EventIdType id = DEM_EVENT_IPC_E2E_ERROR;
    uint8  uds = 0U;
    uint32 i;

    /* 1. Without a result of the test. One PREFAILED gives no result, two in a row do */
    CHECK(Dem_GetEventUdsStatus(id, &uds) == E_OK, "GetEventUdsStatus");
    CHECK(uds == UDS_NOT_TESTED, "Status byte before the first test");
    CHECK(uds_after(id, DEM_EVENT_STATUS_PREFAILED) == UDS_NOT_TESTED, "Failed after one PREFAILED");
    CHECK(uds_after(id, DEM_EVENT_STATUS_PREPASSED) == UDS_NOT_TESTED, "Passed after one PREPASSED");
    CHECK(uds_after(id, DEM_EVENT_STATUS_PREFAILED) == UDS_NOT_TESTED, "PREPASSED does not restart the count");
    CHECK(uds_after(id, DEM_EVENT_STATUS_PREFAILED) == UDS_FAILED, "Status byte after two PREFAILED");

    /* 2. Three PREPASSED in a row take back testFailed, and nothing else */
    CHECK(uds_after(id, DEM_EVENT_STATUS_PREPASSED) == UDS_FAILED, "Passed after one PREPASSED");
    CHECK(uds_after(id, DEM_EVENT_STATUS_PREPASSED) == UDS_FAILED, "Passed after two PREPASSED");
    CHECK(uds_after(id, DEM_EVENT_STATUS_PREFAILED) == UDS_FAILED, "Status byte after one PREFAILED");
    CHECK(uds_after(id, DEM_EVENT_STATUS_PREPASSED) == UDS_FAILED, "PREFAILED does not restart the count");
    CHECK(uds_after(id, DEM_EVENT_STATUS_PREPASSED) == UDS_FAILED, "PREFAILED does not restart the count");
    CHECK(uds_after(id, DEM_EVENT_STATUS_PREPASSED) == UDS_HEALED, "Status byte after three PREPASSED");

    /* 3. PASSED and FAILED count at once, and start both counts again */
    CHECK(uds_after(id, DEM_EVENT_STATUS_PREFAILED) == UDS_HEALED, "Failed after one PREFAILED");
    CHECK(uds_after(id, DEM_EVENT_STATUS_PASSED) == UDS_HEALED, "Status byte after PASSED");
    CHECK(uds_after(id, DEM_EVENT_STATUS_PREFAILED) == UDS_HEALED, "PASSED does not restart the count");
    CHECK(uds_after(id, DEM_EVENT_STATUS_FAILED) == UDS_FAILED, "Status byte after FAILED");
    CHECK(uds_after(id, DEM_EVENT_STATUS_PASSED) == UDS_HEALED, "Status byte after PASSED");
    CHECK(uds_after(id, DEM_EVENT_STATUS_PREFAILED) == UDS_HEALED, "FAILED does not restart the count");

    /* 4. An event that has only passed. The confirmed fault of another event does not matter */
    CHECK(uds_after(DEM_EVENT_IPC_FRAME_TIMEOUT, DEM_EVENT_STATUS_PASSED) == UDS_PASSED, "Passed, never failed");
    for (i = 0U; i < 300U; i++)
    {
        CHECK(uds_after(DEM_EVENT_IPC_FRAME_TIMEOUT, DEM_EVENT_STATUS_PREPASSED) == UDS_PASSED, "Many PREPASSED");
    }

    /* 5. Unknown report, unknown event, no place for the result */
    CHECK(Dem_SetEventStatus(id, DEM_EVENT_STATUS_PREFAILED + 1U) == E_NOT_OK, "Unknown report accepted");
    CHECK(Dem_SetEventStatus(id, 0xEEU) == E_NOT_OK, "Unknown report accepted");
    CHECK(Dem_SetEventStatus(0x9999U, DEM_EVENT_STATUS_FAILED) == E_NOT_OK, "Unknown event accepted");
    CHECK(Dem_GetEventUdsStatus(0x9999U, &uds) == E_NOT_OK, "Unknown event read");
    CHECK(Dem_GetEventUdsStatus(id, NULL_PTR) == E_NOT_OK, "NULL accepted");
    (void)Dem_GetEventUdsStatus(id, &uds);
    CHECK(uds == UDS_HEALED, "Status byte changed by a refused report");
    return PASS;
}

/* Freeze frame whose bytes are all different from the ones of the other numbers */
static Dem_FreezeFrameType make_frame(uint32 Number)
{
    uint8               bytes[sizeof(Dem_FreezeFrameType)];
    Dem_FreezeFrameType frame;
    uint32              i;

    for (i = 0U; i < sizeof(bytes); i++) { bytes[i] = (uint8)(1U + i + (sizeof(bytes) * Number)); }
    (void)memcpy(&frame, bytes, sizeof(frame));
    return frame;
}

static Std_ReturnType store_frame(Dem_EventIdType EventId, uint32 Number)
{
    const Dem_FreezeFrameType frame = make_frame(Number);

    return Dem_SetFreezeFrameData(EventId, &frame);
}

static boolean frame_is(Dem_EventIdType EventId, uint32 Number)
{
    const Dem_FreezeFrameType expected = make_frame(Number);
    Dem_FreezeFrameType       stored   = { 0 };

    return ((Dem_GetFreezeFrameData(EventId, &stored) == E_OK) &&
            (memcmp(&stored, &expected, sizeof(stored)) == 0)) ? TRUE : FALSE;
}

static int test_freeze_frames(void)
{
    static const Dem_EventIdType captured[8] = {
        DEM_EVENT_SAFETY_ENVELOPE_VIOLATED, DEM_EVENT_AI_CMD_PLAUSIBILITY_FAILED,
        DEM_EVENT_SAFE_STATE_ENTRY,         DEM_EVENT_SAFE_STATE_TIMEOUT,
        DEM_EVENT_WHEEL_SPEED_DELTA_HIGH,   DEM_EVENT_YAW_RATE_IMPLAUSIBLE,
        DEM_EVENT_ROAD_MU_LOW_CONFIDENCE,   DEM_EVENT_SENSOR_REDUNDANCY_FAIL };
    const Dem_FreezeFrameType kept = make_frame(9U);
    Dem_FreezeFrameType frame = kept;
    uint32 i;

    /* 1. Nothing is stored for an unknown event or without data, and nothing is read then */
    CHECK(store_frame(0x9999U, 0U) == E_NOT_OK, "Freeze frame of an unknown event");
    CHECK(store_frame(0U, 0U) == E_NOT_OK, "Freeze frame of the event 0");
    CHECK(Dem_SetFreezeFrameData(captured[0], NULL_PTR) == E_NOT_OK, "Freeze frame without data accepted");
    CHECK(Dem_GetFreezeFrameData(0x9999U, &frame) == E_NOT_OK, "Read for an unknown event");
    CHECK(Dem_GetFreezeFrameData(0U, &frame) == E_NOT_OK, "Read for the event 0");
    CHECK(Dem_GetFreezeFrameData(captured[0], &frame) == E_NOT_OK, "Read without a freeze frame");
    CHECK(memcmp(&frame, &kept, sizeof(frame)) == 0, "Written without a freeze frame");

    /* 2. The first frame of a failure stays until the event has passed. After that it can
     *    still be read, and the next failure replaces it */
    CHECK(store_frame(captured[0], 1U) == E_OK, "Freeze frame refused");
    CHECK(Dem_GetFreezeFrameData(captured[0], NULL_PTR) == E_NOT_OK, "Read without a place for the data");
    CHECK(store_frame(captured[0], 2U) == E_OK, "Second freeze frame not ignored");
    CHECK(frame_is(captured[0], 1U), "First freeze frame replaced during the failure");
    CHECK(Dem_SetEventStatus(captured[0], DEM_EVENT_STATUS_PASSED) == E_OK, "PASSED");
    CHECK(frame_is(captured[0], 1U), "Freeze frame lost after healing");
    CHECK(store_frame(captured[0], 3U) == E_OK, "Freeze frame not updated after healing");
    CHECK(frame_is(captured[0], 3U), "Old freeze frame after a new failure");

    /* 3. The replaced frame needs no further place: seven other events have one, a ninth
     *    event has none. The events keep their own frames */
    for (i = 1U; i < 8U; i++)
    {
        CHECK(store_frame(captured[i], 3U + i) == E_OK, "Freeze frame refused");
    }
    CHECK(store_frame(DEM_EVENT_IPC_E2E_ERROR, 0U) == E_NOT_OK, "Freeze frame stored without a free place");
    CHECK(Dem_SetEventStatus(captured[5], DEM_EVENT_STATUS_PASSED) == E_OK, "PASSED");
    CHECK(store_frame(DEM_EVENT_IPC_E2E_ERROR, 0U) == E_NOT_OK, "Healing has freed a place");
    CHECK(Dem_GetFreezeFrameData(DEM_EVENT_IPC_E2E_ERROR, &frame) == E_NOT_OK, "Read without a freeze frame");
    for (i = 0U; i < 8U; i++)
    {
        CHECK(frame_is(captured[i], 3U + i), "Freeze frame of another event");
    }
    return PASS;
}

int test_dem(void)
{
    if (test_dem_status() != PASS)    { return FAIL; }
    if (test_freeze_frames() != PASS) { return FAIL; }

    printf("PASS: DEM (debouncing, status byte, freeze frames)\n");
    return PASS;
}
