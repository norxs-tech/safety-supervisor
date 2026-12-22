/**
 * =====================================================================================
 * @file        OtaRollback_Port.c
 * @brief       Port of the bank decision for a build without update support.
 *
 *              The integrator replaces this file with one for the device: signature check
 *              with the HSE, boot pointer, reset cause and standby RAM. Until then no
 *              bank B is accepted and the firmware stays on bank A.
 * @project     Autonomous Safety-Supervisor Gateway (SEooC)
 * @standards   ISO 26262-6, UN R156
 * @author      norxs-lab
 * @copyright   (c) 2026 norxs Technology LLC. All rights reserved.
 *              Contact: contact@norxs.com | https://www.norxs.com/
 * @license     SPDX-License-Identifier: LicenseRef-norxs-RI-1.0
 * @history
 * Version      Date        Author          Modification
 * 0.10.0       2026-12-22  norxs-lab       Created
 * =====================================================================================
 */

#include "OtaRollback.h"

/* ARMv7-M Application Interrupt and Reset Control Register (ARM DDI 0403E §B3.2.6) */
#define SCB_AIRCR                     (*((volatile uint32 *)0xE000ED0CUL))
#define SCB_AIRCR_SYSRESETREQ         (0x05FA0004UL)

static uint32 OTA_PortNv[OTA_NV_WORDS];

boolean OTA_Port_IsBankBSigned(void)
{
    return FALSE;
}

boolean OTA_Port_WasWatchdogReset(void)
{
    return FALSE;
}

void OTA_Port_ClearWatchdogReset(void)
{
    /* Nothing to clear without a reset cause */
}

void OTA_Port_SelectBank(OTA_BankType Bank)
{
    (void)Bank; /* Only bank A exists in this port */
}

uint32 OTA_Port_ReadNv(uint32 Index)
{
    return (Index < OTA_NV_WORDS) ? OTA_PortNv[Index] : 0U;
}

void OTA_Port_WriteNv(uint32 Index, uint32 Value)
{
    if (Index < OTA_NV_WORDS)
    {
        OTA_PortNv[Index] = Value;
    }
}

void OTA_Port_SystemReset(void)
{
    __asm volatile ("dsb 0xF" ::: "memory");
    SCB_AIRCR = SCB_AIRCR_SYSRESETREQ;
    __asm volatile ("dsb 0xF" ::: "memory");
    for (;;)
    {
        __asm volatile ("wfi");
    }
}
