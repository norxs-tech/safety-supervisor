/**
 * =====================================================================================
 * @file        Dem.c
 * @brief       AUTOSAR R25-11 Diagnostic Event Manager (DEM): Implementation
 *              Debounces the reports of the monitors, keeps the status byte of every
 *              DTC and up to DEM_MAX_FREEZE_FRAMES freeze frames.
 *
 *              ─────────────────────────────────────────────────────────────────────
 *              FAILED                                  → test failed
 *              PREFAILED × DEM_FAULT_CONFIRM_THRESHOLD → test failed
 *              PASSED                                  → test passed
 *              PREPASSED × DEM_PASS_CONFIRM_THRESHOLD  → test passed
 *              ─────────────────────────────────────────────────────────────────────
 *              The PRE reports count in a row: a report of the other kind starts the
 *              count again.
 *
 *              Status byte (ISO 14229-1, annex D). A failed test confirms the DTC at once.
 *              A passed test takes back testFailed only. An operation cycle lasts from
 *              reset to reset; the DTC is stored over the reset only if the integrator
 *              writes it to the NvM in Dem_RequestNvmWrite().
 *
 * @project     Autonomous Safety-Supervisor Gateway (SEooC)
 * @standards   ISO 26262-6 ASIL D, AUTOSAR R25-11 SWS_DiagnosticEventManager
 * @author      norxs-lab
 * @copyright   (c) 2026 norxs Technology LLC. All rights reserved.
 *              Contact: contact@norxs.com | https://www.norxs.com/
 * @license     SPDX-License-Identifier: LicenseRef-norxs-RI-1.0
 * =====================================================================================
 */

#include "Dem.h"

/*=====================================================================================
 * DEM Configuration Constants
 *====================================================================================*/
#define DEM_MAX_EVENTS              (20U) /**< Total registered DTC events              */
#define DEM_FAULT_CONFIRM_THRESHOLD (2U)  /**< PREFAILED reports in a row: test failed  */
#define DEM_PASS_CONFIRM_THRESHOLD  (3U)  /**< PREPASSED reports in a row: test passed  */
#define DEM_MAX_FREEZE_FRAMES       (8U)  /**< Max concurrent freeze frames stored      */
#define DEM_NO_EVENT                ((Dem_EventIdType)0U) /**< Marks an unused store    */

/*=====================================================================================
 * DEM Event Status Byte (ISO 14229-1, annex D bit-field mapping). Bit 7,
 * warningIndicatorRequested, stays 0: this repository has no warning lamp.
 *====================================================================================*/
#define DEM_UDS_STATUS_TF           (0x01U) /**< testFailed                             */
#define DEM_UDS_STATUS_TFTOC        (0x02U) /**< testFailedThisOperationCycle           */
#define DEM_UDS_STATUS_PDTC         (0x04U) /**< pendingDTC                             */
#define DEM_UDS_STATUS_CDTC         (0x08U) /**< confirmedDTC                           */
#define DEM_UDS_STATUS_TNCSLC       (0x10U) /**< testNotCompletedSinceLastClear         */
#define DEM_UDS_STATUS_TFSLC        (0x20U) /**< testFailedSinceLastClear               */
#define DEM_UDS_STATUS_TNCTOC       (0x40U) /**< testNotCompletedThisOperationCycle     */
#define DEM_UDS_STATUS_INITIAL      (DEM_UDS_STATUS_TNCSLC | DEM_UDS_STATUS_TNCTOC)
#define DEM_UDS_STATUS_AFTER_FAIL   (DEM_UDS_STATUS_TF   | DEM_UDS_STATUS_TFTOC | \
                                     DEM_UDS_STATUS_PDTC | DEM_UDS_STATUS_CDTC  | \
                                     DEM_UDS_STATUS_TFSLC)

/*=====================================================================================
 * Internal DEM Event Table Entry
 *====================================================================================*/
typedef struct
{
    Dem_EventIdType     EventId;
    uint8               UdsStatusByte;         /**< ISO 14229-1, annex D composite status  */
    uint8               FailedCount;           /**< PREFAILED reports in a row           */
    uint8               PassedCount;           /**< PREPASSED reports in a row           */
    boolean             FreezeFrameCaptured;   /**< TRUE if freeze frame already stored  */
    boolean             NvmWritePending;       /**< TRUE: changed since last NvM write   */
} Dem_EventTableEntry;

/*=====================================================================================
 * Internal Freeze Frame Storage
 *====================================================================================*/
typedef struct
{
    Dem_EventIdType      EventId;              /**< DEM_NO_EVENT: nothing stored         */
    Dem_FreezeFrameType  Data;
} Dem_FreezeFrameStorage;

/*=====================================================================================
 * Module State
 *====================================================================================*/
#define DEM_START_SEC_VAR_INIT_UNSPECIFIED
#include "MemMap.h"

/* Known event IDs registered in DEM: order matches DEM_MAX_EVENTS */
static Dem_EventTableEntry Dem_EventTable[DEM_MAX_EVENTS] =
{
    { DEM_EVENT_SAFETY_ENVELOPE_VIOLATED,    DEM_UDS_STATUS_INITIAL, 0U, 0U, FALSE, FALSE },
    { DEM_EVENT_AI_CMD_PLAUSIBILITY_FAILED,  DEM_UDS_STATUS_INITIAL, 0U, 0U, FALSE, FALSE },
    { DEM_EVENT_SAFE_STATE_ENTRY,            DEM_UDS_STATUS_INITIAL, 0U, 0U, FALSE, FALSE },
    { DEM_EVENT_SAFE_STATE_TIMEOUT,          DEM_UDS_STATUS_INITIAL, 0U, 0U, FALSE, FALSE },
    { DEM_EVENT_WHEEL_SPEED_DELTA_HIGH,      DEM_UDS_STATUS_INITIAL, 0U, 0U, FALSE, FALSE },
    { DEM_EVENT_YAW_RATE_IMPLAUSIBLE,        DEM_UDS_STATUS_INITIAL, 0U, 0U, FALSE, FALSE },
    { DEM_EVENT_ROAD_MU_LOW_CONFIDENCE,      DEM_UDS_STATUS_INITIAL, 0U, 0U, FALSE, FALSE },
    { DEM_EVENT_SENSOR_REDUNDANCY_FAIL,      DEM_UDS_STATUS_INITIAL, 0U, 0U, FALSE, FALSE },
    { DEM_EVENT_IPC_E2E_ERROR,               DEM_UDS_STATUS_INITIAL, 0U, 0U, FALSE, FALSE },
    { DEM_EVENT_IPC_BUFFER_OVERFLOW,         DEM_UDS_STATUS_INITIAL, 0U, 0U, FALSE, FALSE },
    { DEM_EVENT_IPC_FRAME_TIMEOUT,           DEM_UDS_STATUS_INITIAL, 0U, 0U, FALSE, FALSE },
    { DEM_EVENT_OTA_ROLLBACK_TRIGGERED,      DEM_UDS_STATUS_INITIAL, 0U, 0U, FALSE, FALSE },
    { DEM_EVENT_WDGM_ALIVE_SUPERVISION_FAIL, DEM_UDS_STATUS_INITIAL, 0U, 0U, FALSE, FALSE },
    { DEM_EVENT_WDGM_DEADLINE_FAIL,          DEM_UDS_STATUS_INITIAL, 0U, 0U, FALSE, FALSE },
    { DEM_EVENT_WDGM_LOGICAL_FAIL,           DEM_UDS_STATUS_INITIAL, 0U, 0U, FALSE, FALSE },
    { DEM_EVENT_CSM_MAC_VERIFICATION_FAIL,   DEM_UDS_STATUS_INITIAL, 0U, 0U, FALSE, FALSE },
    { DEM_EVENT_CSM_KEY_NOT_VALID,           DEM_UDS_STATUS_INITIAL, 0U, 0U, FALSE, FALSE },
    { DEM_EVENT_OS_TASK_OVERRUN,             DEM_UDS_STATUS_INITIAL, 0U, 0U, FALSE, FALSE },
    { DEM_EVENT_SBST_FAILURE,                DEM_UDS_STATUS_INITIAL, 0U, 0U, FALSE, FALSE },
    { DEM_EVENT_DATA_CORRUPTED,              DEM_UDS_STATUS_INITIAL, 0U, 0U, FALSE, FALSE },
};

static Dem_FreezeFrameStorage Dem_FreezeFrames[DEM_MAX_FREEZE_FRAMES];

#define DEM_STOP_SEC_VAR_INIT_UNSPECIFIED
#include "MemMap.h"

/*=====================================================================================
 * Internal: Find event table entry by EventId
 *====================================================================================*/
#define DEM_START_SEC_CODE
#include "MemMap.h"

static Dem_EventTableEntry * Dem_FindEvent(Dem_EventIdType EventId)
{
    Dem_EventTableEntry * found = NULL_PTR;
    uint8 i;

    for (i = 0U; i < DEM_MAX_EVENTS; i++)
    {
        if (Dem_EventTable[i].EventId == EventId)
        {
            found = &Dem_EventTable[i];
            break;
        }
    }

    return found;
}

/*=====================================================================================
 * Internal: Find the freeze frame of an event, or an unused store with DEM_NO_EVENT
 *====================================================================================*/
static Dem_FreezeFrameStorage * Dem_FindFreezeFrame(Dem_EventIdType EventId)
{
    Dem_FreezeFrameStorage * found = NULL_PTR;
    uint8 i;

    for (i = 0U; i < DEM_MAX_FREEZE_FRAMES; i++)
    {
        if (Dem_FreezeFrames[i].EventId == EventId)
        {
            found = &Dem_FreezeFrames[i];
            break;
        }
    }

    return found;
}

/*=====================================================================================
 * Internal: Copy a freeze frame byte by byte
 *====================================================================================*/
static void Dem_CopyFreezeFrame(
    Dem_FreezeFrameType       * const Destination,
    const Dem_FreezeFrameType * const Source)
{
    uint8       * const dstBytes = (uint8 *)Destination;
    const uint8 * const srcBytes = (const uint8 *)Source;
    uint8               i;

    for (i = 0U; i < (uint8)sizeof(Dem_FreezeFrameType); i++)
    {
        dstBytes[i] = srcBytes[i];
    }
}

/*=====================================================================================
 * Internal: request to store the event table
 *  Task of the integrator: start the write of an NvM block with the event table here. Without
 *  it the DTCs are kept until the reset.
 *====================================================================================*/
static void Dem_RequestNvmWrite(void)
{
    /* Write of the NvM block of the integrator */
}

/*=====================================================================================
 * Internal: result of the test after the debouncing
 *====================================================================================*/
static void Dem_TestFailed(Dem_EventTableEntry * const entry)
{
    /* confirmedDTC is set with the first failed test and does not wait for a second
     * operation cycle */
    entry->UdsStatusByte   = DEM_UDS_STATUS_AFTER_FAIL;
    entry->NvmWritePending = TRUE;
    Dem_RequestNvmWrite();
}

static void Dem_TestPassed(Dem_EventTableEntry * const entry)
{
    /* The other bits stay: the test has failed in this operation cycle, and confirmedDTC
     * is taken back by the UDS service $14 only */
    entry->UdsStatusByte &= (uint8)(~(DEM_UDS_STATUS_TF | DEM_UDS_STATUS_INITIAL));

    /* The next failure stores a new freeze frame */
    entry->FreezeFrameCaptured = FALSE;
}

/*=====================================================================================
 * Dem_SetEventStatus
 *====================================================================================*/
Std_ReturnType Dem_SetEventStatus(
    Dem_EventIdType     EventId,
    Dem_EventStatusType EventStatus)
{
    Std_ReturnType              retVal = E_NOT_OK;
    Dem_EventTableEntry * const entry  = Dem_FindEvent(EventId);

    if (entry != NULL_PTR)
    {
        retVal = E_OK;

        switch (EventStatus)
        {
            case DEM_EVENT_STATUS_FAILED:
            {
                entry->FailedCount = 0U;
                entry->PassedCount = 0U;
                Dem_TestFailed(entry);
                break;
            }

            case DEM_EVENT_STATUS_PREFAILED:
            {
                entry->PassedCount = 0U;
                entry->FailedCount++;
                if (entry->FailedCount >= DEM_FAULT_CONFIRM_THRESHOLD)
                {
                    entry->FailedCount = 0U;
                    Dem_TestFailed(entry);
                }
                break;
            }

            case DEM_EVENT_STATUS_PASSED:
            {
                entry->FailedCount = 0U;
                entry->PassedCount = 0U;
                Dem_TestPassed(entry);
                break;
            }

            case DEM_EVENT_STATUS_PREPASSED:
            {
                entry->FailedCount = 0U;
                entry->PassedCount++;
                if (entry->PassedCount >= DEM_PASS_CONFIRM_THRESHOLD)
                {
                    entry->PassedCount = 0U;
                    Dem_TestPassed(entry);
                }
                break;
            }

            default:
            {
                retVal = E_NOT_OK; /* Unknown report: nothing is changed */
                break;
            }
        }
    }

    return retVal;
}

/*=====================================================================================
 * Dem_SetFreezeFrameData
 *====================================================================================*/
Std_ReturnType Dem_SetFreezeFrameData(
    Dem_EventIdType           EventId,
    const Dem_FreezeFrameType * const FreezeData)
{
    Std_ReturnType          retVal = E_NOT_OK;
    Dem_EventTableEntry    *entry;
    Dem_FreezeFrameStorage *slot;

    if (FreezeData == NULL_PTR)
    {
        retVal = E_NOT_OK;
    }
    else
    {
        entry = Dem_FindEvent(EventId);

        if ((entry != NULL_PTR) && (entry->FreezeFrameCaptured == FALSE))
        {
            /* The frame of an earlier failure is replaced */
            slot = Dem_FindFreezeFrame(EventId);
            if (slot == NULL_PTR)
            {
                slot = Dem_FindFreezeFrame(DEM_NO_EVENT);
            }

            if (slot != NULL_PTR)
            {
                Dem_CopyFreezeFrame(&slot->Data, FreezeData);
                slot->EventId            = EventId;
                entry->FreezeFrameCaptured = TRUE;
                entry->NvmWritePending   = TRUE;
                Dem_RequestNvmWrite();

                retVal = E_OK;
            }
        }
        else if (entry != NULL_PTR)
        {
            retVal = E_OK; /* Freeze frame already stored, silently OK */
        }
        else
        {
            retVal = E_NOT_OK;
        }
    }

    return retVal;
}

/*=====================================================================================
 * Dem_GetFreezeFrameData
 *====================================================================================*/
Std_ReturnType Dem_GetFreezeFrameData(
    Dem_EventIdType             EventId,
    Dem_FreezeFrameType * const FreezeData)
{
    Std_ReturnType                retVal = E_NOT_OK;
    const Dem_FreezeFrameStorage *slot;

    if ((FreezeData != NULL_PTR) && (Dem_FindEvent(EventId) != NULL_PTR))
    {
        slot = Dem_FindFreezeFrame(EventId);

        if (slot != NULL_PTR)
        {
            Dem_CopyFreezeFrame(FreezeData, &slot->Data);
            retVal = E_OK;
        }
    }

    return retVal;
}

/*=====================================================================================
 * Dem_GetEventUdsStatus: ISO 14229-1, annex D statusOfDTC readout (UDS $19)
 *====================================================================================*/
Std_ReturnType Dem_GetEventUdsStatus(
    Dem_EventIdType   EventId,
    uint8     * const UdsStatus)
{
    Std_ReturnType             retVal = E_NOT_OK;
    const Dem_EventTableEntry *entry;

    if (UdsStatus != NULL_PTR)
    {
        entry = Dem_FindEvent(EventId);

        if (entry != NULL_PTR)
        {
            *UdsStatus = entry->UdsStatusByte;
            retVal     = E_OK;
        }
    }

    return retVal;
}

#define DEM_STOP_SEC_CODE
#include "MemMap.h"
