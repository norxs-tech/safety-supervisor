/**
 * =====================================================================================
 * @file        Sbst.h
 * @brief       Start-up self-test: public interface.
 *
 *              The self-test has two parts. Reset_Handler() tests the data memory with
 *              Sbst_March.h before anything uses it. Sbst_Run() checks the vector table and
 *              the access to the FPU after the start of the hardware watchdog. A core that
 *              fails one of them does not start the scheduler.
 * @project     Autonomous Safety-Supervisor Gateway (SEooC)
 * @standards   ISO 26262-5 ASIL D (annex D), ISO 26262-6, AUTOSAR R25-11
 * @author      norxs-lab
 * @copyright   (c) 2026 norxs Technology LLC. All rights reserved.
 *              Contact: contact@norxs.com | https://www.norxs.com/
 * @license     SPDX-License-Identifier: LicenseRef-norxs-RI-1.0
 * =====================================================================================
 */

#ifndef SBST_H
#define SBST_H

#include "Platform_Types.h"

/*=====================================================================================
 * Result Codes
 *====================================================================================*/
typedef uint8 Sbst_ResultType;
#define SBST_OK                 ((Sbst_ResultType)0x00U)
#define SBST_E_VECTOR_TABLE     ((Sbst_ResultType)0x02U)  /**< Vector table corrupted  */
#define SBST_E_FPU              ((Sbst_ResultType)0x03U)  /**< FPU not enabled         */

/*=====================================================================================
 * API Declarations
 *====================================================================================*/

/**
 * @brief  Check the first two entries of the vector table against the linker symbols, and
 *         the access to the FPU, which the ABI with hardware floating point needs.
 * @return SBST_OK or the result code of the first check that fails.
 * @req    SSR-OS-005
 */
extern Sbst_ResultType Sbst_Run(void);

#endif /* SBST_H */
