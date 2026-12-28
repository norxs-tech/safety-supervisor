/**
 * =====================================================================================
 * @file        sim_swt.c
 * @brief       Model of the Software Watchdog Timer of the NXP S32G for the unit tests.
 * @project     Autonomous Safety-Supervisor Gateway (SEooC)
 * @standards   ISO 26262-6 (unit verification)
 * @author      norxs-lab
 * @copyright   (c) 2026 norxs Technology LLC. All rights reserved.
 *              Contact: contact@norxs.com | https://www.norxs.com/
 * @license     SPDX-License-Identifier: LicenseRef-norxs-RI-1.0
 * =====================================================================================
 */

#include "sim_swt.h"

#define TICKS_PER_MS     (48000U)

SimSwt_StateType SimSwt;

uint32 SimSwt_ReadRegister(uint32 Offset);
void SimSwt_WriteRegister(uint32 Offset, uint32 Value);

void SimSwt_Start(uint32 Control, uint32 Timeout)
{
    SimSwt = (SimSwt_StateType){ .Control = Control, .Timeout = Timeout, .Counter = Timeout };
}

uint32 SimSwt_ReadRegister(uint32 Offset)
{
    uint32 value = 0U;

    if (Offset == 0x00U)      { value = SimSwt.Control; }
    else if (Offset == 0x08U) { value = SimSwt.Timeout; }
    else                      { SimSwt.Errors++; }

    return value;
}

void SimSwt_WriteRegister(uint32 Offset, uint32 Value)
{
    const boolean locked = ((SimSwt.Control & (SIM_SWT_SLK | SIM_SWT_HLK)) != 0U) ? TRUE : FALSE;

    if (Offset == 0x10U)
    {
        if ((Value == 0xB480U) && (SimSwt.FirstWord == TRUE))
        {
            SimSwt.Counter = SimSwt.Timeout;
            SimSwt.Services++;
        }
        SimSwt.FirstWord = (Value == 0xA602U) ? TRUE : FALSE;
    }
    else if ((Offset != 0x00U) && (Offset != 0x08U))
    {
        SimSwt.Errors++;
    }
    else if (locked == TRUE)
    {
        /* Read only until the reset of the device: the write is an invalid access */
        SimSwt.Errors++;
    }
    else if (Offset == 0x08U)
    {
        SimSwt.Timeout = Value;
    }
    else
    {
        if (((SimSwt.Control & SIM_SWT_WEN) == 0U) && ((Value & SIM_SWT_WEN) != 0U))
        {
            SimSwt.Counter = SimSwt.Timeout;
        }
        SimSwt.Control = Value;
    }
}

void SimSwt_Advance(uint32 Milliseconds)
{
    const uint64 ticks = (uint64)Milliseconds * TICKS_PER_MS;

    if ((SimSwt.Control & SIM_SWT_WEN) == 0U)
    {
        /* Stands still */
    }
    else if (ticks < SimSwt.Counter)
    {
        SimSwt.Counter -= (uint32)ticks;
    }
    else
    {
        SimSwt.Resets++;
        SimSwt.Counter = SimSwt.Timeout;
    }
}
