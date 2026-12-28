/**
 * =====================================================================================
 * @file        SafeData.c
 * @brief       Variables that are stored twice: the value and its bitwise inverse.
 * @project     Autonomous Safety-Supervisor Gateway (SEooC)
 * @standards   ISO 26262-6 ASIL D
 * @author      norxs-lab
 * @copyright   (c) 2026 norxs Technology LLC. All rights reserved.
 *              Contact: contact@norxs.com | https://www.norxs.com/
 * @license     SPDX-License-Identifier: LicenseRef-norxs-RI-1.0
 * =====================================================================================
 */

#include "SafeData.h"

/* In the unit tests an interrupt can come before every byte, and the bytes that are stored
 * twice are recorded for the fault injection (tests/sim_core.c) */
#ifdef UNIT_TEST_BUILD
extern void SimCore_Step(const volatile uint8 *Value, const volatile uint8 *Inverse);
#define SAFE_DATA_STEP(value, inverse)  SimCore_Step((value), (inverse))
#else
#define SAFE_DATA_STEP(value, inverse)  ((void)0)
#endif

/*=====================================================================================
 * SafeData_Store
 *====================================================================================*/
void SafeData_Store(volatile uint8 * const Value, volatile uint8 * const Inverse,
                    const uint8 * const Source, uint32 Bytes)
{
    uint32 i;

    for (i = 0U; i < Bytes; i++)
    {
        SAFE_DATA_STEP(&Value[i], &Inverse[i]);
        Value[i]   = Source[i];
        Inverse[i] = (uint8)(Source[i] ^ 0xFFU);
    }
}

/*=====================================================================================
 * SafeData_Load
 *  Every byte is read once. The value that goes to the caller is the one that was compared.
 *====================================================================================*/
boolean SafeData_Load(uint8 * const Target, const volatile uint8 * const Value,
                      const volatile uint8 * const Inverse, uint32 Bytes)
{
    boolean intact = TRUE;
    uint8   byte;
    uint32  i;

    for (i = 0U; i < Bytes; i++)
    {
        SAFE_DATA_STEP(&Value[i], &Inverse[i]);
        byte      = Value[i];
        Target[i] = byte;
        if ((byte ^ Inverse[i]) != 0xFFU)
        {
            intact = FALSE;
        }
    }

    if (intact == FALSE)
    {
        for (i = 0U; i < Bytes; i++)
        {
            Target[i] = 0U;
        }
    }

    return intact;
}
