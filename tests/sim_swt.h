/**
 * =====================================================================================
 * @file        sim_swt.h
 * @brief       Model of the Software Watchdog Timer (SWT) of the NXP S32G for the unit tests:
 *              lock, service sequence of two words, counter with 48 MHz and reset.
 *
 *              Registers and bits as in NXP's driver for the SWT in Zephyr
 *              (drivers/watchdog/wdt_nxp_s32.c), written here a second time and not taken
 *              from WdgM.c.
 * @project     Autonomous Safety-Supervisor Gateway (SEooC)
 * @standards   ISO 26262-6 (unit verification)
 * @author      norxs-lab
 * @copyright   (c) 2026 norxs Technology LLC. All rights reserved.
 *              Contact: contact@norxs.com | https://www.norxs.com/
 * @license     SPDX-License-Identifier: LicenseRef-norxs-RI-1.0
 * =====================================================================================
 */

#ifndef SIM_SWT_H
#define SIM_SWT_H

#include "Platform_Types.h"

#define SIM_SWT_WEN      (0x00000001U)
#define SIM_SWT_FRZ      (0x00000002U)
#define SIM_SWT_STP      (0x00000004U)
#define SIM_SWT_SLK      (0x00000010U)
#define SIM_SWT_HLK      (0x00000020U)
#define SIM_SWT_ITR      (0x00000040U)
#define SIM_SWT_WND      (0x00000080U)
#define SIM_SWT_RIA      (0x00000100U)
#define SIM_SWT_SMD_1    (0x00000200U)
#define SIM_SWT_SMD_2    (0x00000400U)
#define SIM_SWT_MAP      (0xFF000000U)
#define SIM_SWT_50_MS    (2400000U)       /**< 50 ms with 48 MHz                      */

typedef struct
{
    uint32  Control;
    uint32  Timeout;
    uint32  Counter;
    boolean FirstWord;                    /**< 0xA602 was the last service word       */
    uint32  Services;                     /**< Complete service sequences             */
    uint32  Resets;                       /**< The counter has reached zero           */
    uint32  Errors;                       /**< Access to a register that is not used,
                                           *   or write to a locked one               */
} SimSwt_StateType;

extern SimSwt_StateType SimSwt;

/** @brief State after the reset of the device, with these two registers set by the boot. */
extern void SimSwt_Start(uint32 Control, uint32 Timeout);

/** @brief Let the time pass. */
extern void SimSwt_Advance(uint32 Milliseconds);

#endif /* SIM_SWT_H */
