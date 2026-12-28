/**
 * =====================================================================================
 * @file        test_ota.c
 * @brief       Decision about the firmware bank: trial boot, commit count, rollback, unsigned image,
 *              image that cannot start, loss of the retained memory. The port of the integrator is a
 *              part of this file.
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
#include "OtaRollback.h"
#include "Os.h"
#include "sim_core.h"
#include "sim_swt.h"

/*=====================================================================================
 * Port of the integrator
 *====================================================================================*/
static uint32       Test_OtaNv[OTA_NV_WORDS];
static boolean      Test_OtaSigned;
static boolean      Test_OtaWatchdog;
static OTA_BankType Test_OtaBank;
static uint32       Test_OtaResets;

boolean OTA_Port_IsBankBSigned(void)        { return Test_OtaSigned; }
boolean OTA_Port_WasWatchdogReset(void)     { return Test_OtaWatchdog; }
void    OTA_Port_ClearWatchdogReset(void)   { Test_OtaWatchdog = FALSE; }
void    OTA_Port_SelectBank(OTA_BankType b) { Test_OtaBank = b; }
uint32  OTA_Port_ReadNv(uint32 i)           { return Test_OtaNv[i]; }
void    OTA_Port_WriteNv(uint32 i, uint32 v) { Test_OtaNv[i] = v; }
void    OTA_Port_SystemReset(void)          { Test_OtaResets++; }

/*=====================================================================================
 * ota: trial boot, commit count, rollback
 *====================================================================================*/
/* A boot of the device with an image that does not pass its self-test. TRUE if the scheduler does
 * not start and the hardware watchdog resets the device */
static boolean faulty_image_is_reset(void)
{
    Std_ReturnType start;

    reset_device(0.0f);
    SimCore.Cpacr = 0U;
    start = Os_Start();
    SimSwt_Advance(50U);
    return ((start == E_NOT_OK) && (SimSwt.Resets == 1U)) ? TRUE : FALSE;
}

/* The next boot changes neither the bank nor the state, and needs no reset */
static boolean boot_without_decision(uint32 State)
{
    const uint32       resets = Test_OtaResets;
    const OTA_BankType bank   = Test_OtaBank;

    Test_OtaWatchdog = TRUE;
    OTA_RollbackStateMachine_Run();
    return ((OTA_GetCurrentBankStatus() == State) && (Test_OtaResets == resets) &&
            (Test_OtaBank == bank) && (Test_OtaWatchdog == FALSE)) ? TRUE : FALSE;
}

int test_ota(void)
{
    uint32 boot;

    /* 1. Without a request nothing happens, although bank B has a valid signature. With a
     *    request an unsigned bank B is refused */
    Test_OtaSigned = TRUE;
    CHECK(boot_without_decision(OTA_STATE_NO_RECORD), "Trial without a request");
    Test_OtaSigned = FALSE;
    OTA_RequestTrialBoot();
    OTA_RollbackStateMachine_Run();
    CHECK(OTA_GetCurrentBankStatus() == OTA_STATE_BANK_A_ACTIVE, "Unsigned image not refused");
    CHECK((Test_OtaResets == 0U) && (Test_OtaBank == OTA_BANK_A), "Unsigned image started");
    CHECK(boot_without_decision(OTA_STATE_BANK_A_ACTIVE), "Bank A left without a request");

    /* 2. Signed bank B: reset into B, commit only at the 25th boot. A watchdog reset from the
     *    time before the trial does not end it */
    Test_OtaSigned   = TRUE;
    Test_OtaWatchdog = TRUE;
    OTA_RequestTrialBoot();
    OTA_RollbackStateMachine_Run();
    CHECK(Test_OtaBank == OTA_BANK_B, "Bank B not selected");
    CHECK(Test_OtaResets == 1U, "No reset into bank B");
    for (boot = 1U; boot <= OTA_COMMIT_THRESHOLD; boot++)
    {
        CHECK(OTA_GetCurrentBankStatus() == OTA_STATE_BANK_B_RUNNING, "Committed too early");
        OTA_RollbackStateMachine_Run();
    }
    CHECK(OTA_GetCurrentBankStatus() == OTA_STATE_BANK_B_COMMITTED, "Not committed");
    CHECK((Test_OtaBank == OTA_BANK_B) && (Test_OtaResets == 1U), "Left bank B");
    CHECK(boot_without_decision(OTA_STATE_BANK_B_COMMITTED), "Committed bank left");

    /* 3. The retained memory loses its content: the committed bank stays in use */
    (void)memset(Test_OtaNv, 0, sizeof(Test_OtaNv));
    CHECK(boot_without_decision(OTA_STATE_NO_RECORD), "Committed bank left after the loss of the record");

    /* 4. Watchdog reset during the trial: back to bank A, and bank B stays locked */
    OTA_RequestTrialBoot();
    OTA_RollbackStateMachine_Run();
    OTA_RollbackStateMachine_Run();
    Test_OtaWatchdog = TRUE;
    Test_OtaResets   = 0U;
    OTA_RollbackStateMachine_Run();
    CHECK(Test_OtaBank == OTA_BANK_A, "No rollback after a watchdog reset");
    CHECK(Test_OtaResets == 1U, "No reset into bank A");
    CHECK(OTA_GetCurrentBankStatus() == OTA_STATE_BANK_B_LOCKED, "Bank B not locked");
    CHECK(boot_without_decision(OTA_STATE_BANK_B_LOCKED), "Locked bank started again");

    /* 5. The rejected image is not started again when the record is lost or invalid. Only a new
     *    request starts a trial */
    (void)memset(Test_OtaNv, 0xFF, sizeof(Test_OtaNv));
    CHECK(boot_without_decision(OTA_STATE_NO_RECORD), "Rejected image started after the loss of the record");
    OTA_RequestTrialBoot();
    Test_OtaNv[1] = 0x5A5A5A5AUL;
    CHECK(boot_without_decision(OTA_STATE_NO_RECORD), "Invalid state accepted");
    OTA_RequestTrialBoot();
    Test_OtaNv[0] = 0x5A5A5A5AUL;
    CHECK(boot_without_decision(OTA_STATE_NO_RECORD), "Request without a valid record accepted");
    OTA_RequestTrialBoot();
    OTA_RollbackStateMachine_Run();
    CHECK(Test_OtaBank == OTA_BANK_B, "No trial after a new request");

    /* 6. This image fails in its self-test at every boot, so it never comes to its scheduler. The
     *    bank is decided before the self-test: the second boot goes back to bank A */
    Test_OtaResets = 0U;
    CHECK(faulty_image_is_reset(), "Image with a failed self-test not reset");
    CHECK((Test_OtaBank == OTA_BANK_B) && (Test_OtaResets == 0U), "Trial ended without a watchdog reset");
    Test_OtaWatchdog = TRUE;
    CHECK(faulty_image_is_reset(), "Image with a failed self-test not reset");
    CHECK((Test_OtaBank == OTA_BANK_A) && (Test_OtaResets == 1U), "No return from an image that cannot start");
    CHECK(OTA_GetCurrentBankStatus() == OTA_STATE_BANK_B_LOCKED, "Bank B not locked");

    printf("PASS: OTA trial boot, commit count, rollback, faulty image, loss of the record\n");
    return PASS;
}
