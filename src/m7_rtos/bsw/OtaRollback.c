/**
 * =====================================================================================
 * @file        OtaRollback.c
 * @brief       Firmware bank decision with trial boot and rollback.
 *
 *              OTA_RequestTrialBoot()
 *                   │
 *              BOOT_PENDING ── signature of B valid ──► BANK_B_RUNNING (reset into B)
 *                   │                                        │
 *                   └─ otherwise ► BANK_A_ACTIVE             ├─ watchdog reset
 *                                                            │    ► BANK_B_LOCKED
 *                                                            │      (reset into A)
 *                                                            └─ OTA_COMMIT_THRESHOLD
 *                                                                 boots ► BANK_B_COMMITTED
 *
 *              A trial needs a request. Without a valid record, at the first start or after
 *              the retained memory has lost its content, the selected bank stays in use: a
 *              locked image is not tried again, and a committed one is not taken back.
 * @project     Autonomous Safety-Supervisor Gateway (SEooC)
 * @standards   ISO 26262-6, UN R156
 * @author      norxs-lab
 * @copyright   (c) 2026 norxs Technology LLC. All rights reserved.
 *              Contact: contact@norxs.com | https://www.norxs.com/
 * @license     SPDX-License-Identifier: LicenseRef-norxs-RI-1.0
 * =====================================================================================
 */

#include "OtaRollback.h"
#include "Dem.h"

/*=====================================================================================
 * Retained Words
 *====================================================================================*/
#define OTA_NV_MAGIC                  (0U)
#define OTA_NV_STATE                  (1U)
#define OTA_NV_TRIAL_BOOTS            (2U)
#define OTA_STATE_MAGIC               (0x07A501BCUL)

/*=====================================================================================
 * Internal: Read / Write State
 *====================================================================================*/
static OTA_StateType OTA_ReadState(void)
{
    OTA_StateType state = OTA_STATE_NO_RECORD;

    if (OTA_Port_ReadNv(OTA_NV_MAGIC) == OTA_STATE_MAGIC)
    {
        state = OTA_Port_ReadNv(OTA_NV_STATE);
    }

    return state;
}

/* The trial count is written first: a power loss in between leaves the old state */
static void OTA_WriteState(OTA_StateType NewState, uint32 TrialBoots)
{
    OTA_Port_WriteNv(OTA_NV_TRIAL_BOOTS, TrialBoots);
    OTA_Port_WriteNv(OTA_NV_STATE, NewState);
    OTA_Port_WriteNv(OTA_NV_MAGIC, OTA_STATE_MAGIC);
}

/*=====================================================================================
 * Internal: Trial boot of bank B
 *====================================================================================*/
static void OTA_HandleTrialBoot(void)
{
    uint32 trialBoots;

    if (OTA_Port_WasWatchdogReset() == TRUE)
    {
        /* The trial image did not keep the watchdog alive: back to bank A for good */
        (void)Dem_SetEventStatus(DEM_EVENT_OTA_ROLLBACK_TRIGGERED,
                                 DEM_EVENT_STATUS_FAILED);
        OTA_Port_SelectBank(OTA_BANK_A);
        OTA_WriteState(OTA_STATE_BANK_B_LOCKED, 0U);
        OTA_Port_ClearWatchdogReset();
        OTA_Port_SystemReset();
    }
    else
    {
        trialBoots = OTA_Port_ReadNv(OTA_NV_TRIAL_BOOTS) + 1U;

        if (trialBoots >= OTA_COMMIT_THRESHOLD)
        {
            OTA_WriteState(OTA_STATE_BANK_B_COMMITTED, 0U);
        }
        else
        {
            OTA_WriteState(OTA_STATE_BANK_B_RUNNING, trialBoots);
        }
    }
}

/*=====================================================================================
 * OTA_RollbackStateMachine_Run: once per boot
 *====================================================================================*/
void OTA_RollbackStateMachine_Run(void)
{
    switch (OTA_ReadState())
    {
        case OTA_STATE_BOOT_PENDING:
        {
            if (OTA_Port_IsBankBSigned() == TRUE)
            {
                OTA_WriteState(OTA_STATE_BANK_B_RUNNING, 0U);
                OTA_Port_ClearWatchdogReset();
                OTA_Port_SelectBank(OTA_BANK_B);
                OTA_Port_SystemReset();
            }
            else
            {
                OTA_WriteState(OTA_STATE_BANK_A_ACTIVE, 0U);
            }
            break;
        }

        case OTA_STATE_BANK_B_RUNNING:
        {
            OTA_HandleTrialBoot();
            break;
        }

        case OTA_STATE_NO_RECORD:
        case OTA_STATE_BANK_A_ACTIVE:
        case OTA_STATE_BANK_B_COMMITTED:
        case OTA_STATE_BANK_B_LOCKED:
        {
            OTA_Port_ClearWatchdogReset();
            break;
        }

        default:
        {
            /* The retained memory holds a value that is no state */
            OTA_WriteState(OTA_STATE_NO_RECORD, 0U);
            OTA_Port_ClearWatchdogReset();
            break;
        }
    }
}

/*=====================================================================================
 * OTA_RequestTrialBoot
 *====================================================================================*/
void OTA_RequestTrialBoot(void)
{
    OTA_WriteState(OTA_STATE_BOOT_PENDING, 0U);
}

/*=====================================================================================
 * OTA_GetCurrentBankStatus
 *====================================================================================*/
uint32 OTA_GetCurrentBankStatus(void)
{
    return (uint32)OTA_ReadState();
}
