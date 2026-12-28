/**
 * =====================================================================================
 * @file        OtaRollback.h
 * @brief       Firmware bank decision with trial boot and rollback: public API.
 *
 *              Bank A holds the firmware in use, bank B a new one. On request a signed bank B
 *              is started on trial and committed after OTA_COMMIT_THRESHOLD boots without a
 *              watchdog reset; a watchdog reset during the trial returns to bank A.
 *
 *              The logic is independent of the hardware. Signature check, bank selection,
 *              reset cause and retained memory are the OTA_Port_* functions, which the
 *              integrator implements for the device. The port in this repository accepts
 *              no bank B.
 *
 *              The hardware watchdog runs during the decision. All port functions that are
 *              called for it have to return within its timeout (AoU-04).
 * @project     Autonomous Safety-Supervisor Gateway (SEooC)
 * @standards   ISO 26262-6, UN R156
 * @author      norxs-lab
 * @copyright   (c) 2026 norxs Technology LLC. All rights reserved.
 *              Contact: contact@norxs.com | https://www.norxs.com/
 * @license     SPDX-License-Identifier: LicenseRef-norxs-RI-1.0
 * =====================================================================================
 */

#ifndef OTA_ROLLBACK_H
#define OTA_ROLLBACK_H

#include "Platform_Types.h"

/** @brief Boots without a watchdog reset until bank B is committed */
#define OTA_COMMIT_THRESHOLD          (25U)

/*=====================================================================================
 * States (retained over resets)
 *====================================================================================*/
typedef uint32 OTA_StateType;
#define OTA_STATE_NO_RECORD           (0x00000000UL)  /**< Selected bank in use, no record */
#define OTA_STATE_BOOT_PENDING        (0x00000001UL)  /**< Bank B may be tried          */
#define OTA_STATE_BANK_A_ACTIVE       (0x00000002UL)  /**< Bank A in use                */
#define OTA_STATE_BANK_B_RUNNING      (0x00000003UL)  /**< Bank B on trial              */
#define OTA_STATE_BANK_B_COMMITTED    (0x00000004UL)  /**< Bank B in use                */
#define OTA_STATE_BANK_B_LOCKED       (0x00000006UL)  /**< Bank A in use, B rejected    */

/*=====================================================================================
 * API Declarations
 *====================================================================================*/

/**
 * @brief  Decide which bank to use. Call once per boot, before the scheduler starts.
 *         Does not return when the decision needs a reset into the other bank.
 */
extern void OTA_RollbackStateMachine_Run(void);

/**
 * @brief  Ask for a trial of bank B at the next boot. Called by the update service after
 *         it has written a new image. The signature is checked at that boot.
 */
extern void OTA_RequestTrialBoot(void);

/**
 * @brief  Current state, for the diagnostic service (UDS 0x22).
 * @return One of OTA_STATE_*.
 */
extern uint32 OTA_GetCurrentBankStatus(void);

/*=====================================================================================
 * Port: implemented by the integrator for the device (OtaRollback_Port.c)
 *====================================================================================*/
typedef uint8 OTA_BankType;
#define OTA_BANK_A                    ((OTA_BankType)0U)
#define OTA_BANK_B                    ((OTA_BankType)1U)

#define OTA_NV_WORDS                  (3U)            /**< Retained 32-bit words        */

/** @brief TRUE only when the signature of bank B was verified with the OTA key. */
extern boolean OTA_Port_IsBankBSigned(void);

/** @brief TRUE when the last reset came from the watchdog. */
extern boolean OTA_Port_WasWatchdogReset(void);

/** @brief Clear the watchdog reset cause. */
extern void OTA_Port_ClearWatchdogReset(void);

/** @brief Select the bank for the next boot. */
extern void OTA_Port_SelectBank(OTA_BankType Bank);

/** @brief Read a word that is retained over resets. */
extern uint32 OTA_Port_ReadNv(uint32 Index);

/** @brief Write a word that is retained over resets. */
extern void OTA_Port_WriteNv(uint32 Index, uint32 Value);

/** @brief Reset the device. Does not return on the target. */
extern void OTA_Port_SystemReset(void);

#endif /* OTA_ROLLBACK_H */
