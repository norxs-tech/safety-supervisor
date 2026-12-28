/**
 * =====================================================================================
 * @file        Sbst.c
 * @brief       Start-up self-test: vector table and access to the FPU. Os_Start() calls it
 *              before the initialization of the components. The test of the data memory is
 *              in Sbst_March.h.
 * @project     Autonomous Safety-Supervisor Gateway (SEooC)
 * @standards   ISO 26262-5 ASIL D (annex D), ISO 26262-6, AUTOSAR R25-11
 * @author      norxs-lab
 * @copyright   (c) 2026 norxs Technology LLC. All rights reserved.
 *              Contact: contact@norxs.com | https://www.norxs.com/
 * @license     SPDX-License-Identifier: LicenseRef-norxs-RI-1.0
 * =====================================================================================
 */

#include "Sbst.h"

/*=====================================================================================
 * Access to the hardware. The unit tests put a model of the core in its place, with faults of
 * the vector table and of the access register of the FPU (tests/sim_core.c).
 *====================================================================================*/
#define SBST_CPACR_CP10_CP11_FULL   (0x00F00000UL)

#ifdef UNIT_TEST_BUILD
extern const uint32 SimCore_StackTop;
extern const uint32 SimCore_ResetHandler;
extern uint32 SimCore_ReadVector(uint32 Index);
extern uint32 SimCore_ReadCpacr(void);
#define SBST_STACK_TOP              SimCore_StackTop
#define SBST_RESET_HANDLER          SimCore_ResetHandler
#define SBST_READ_VECTOR(index)     SimCore_ReadVector(index)
#define SBST_READ_CPACR()           SimCore_ReadCpacr()
#else
#include "Linker_S32G_M7.h"
#define SBST_STACK_TOP              LINKER_VALUE(__stack_top)
#define SBST_RESET_HANDLER          LINKER_VALUE(&Reset_Handler)
#define SBST_READ_VECTOR(index)     (((const volatile uint32 *)__isr_vector_start)[(index)])
#define SBST_READ_CPACR()           (*((const volatile uint32 *)0xE000ED88UL))
#endif

/*=====================================================================================
 * Sbst_Run
 *====================================================================================*/
Sbst_ResultType Sbst_Run(void)
{
    Sbst_ResultType result = SBST_OK;

    /* 1. Vector table: initial SP and Reset vector (thumb bit set) */
    if ((SBST_READ_VECTOR(0U) != SBST_STACK_TOP) ||
        (SBST_READ_VECTOR(1U) != (SBST_RESET_HANDLER | 1UL)))
    {
        result = SBST_E_VECTOR_TABLE;
    }
    /* 2. FPU enabled (CPACR CP10/CP11 full access): hard-float ABI prerequisite */
    else if ((SBST_READ_CPACR() & SBST_CPACR_CP10_CP11_FULL) != SBST_CPACR_CP10_CP11_FULL)
    {
        result = SBST_E_FPU;
    }
    else
    {
        /* Both checks have passed */
    }

    return result;
}
