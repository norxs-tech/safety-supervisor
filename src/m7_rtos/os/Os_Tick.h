/**
 * =====================================================================================
 * @file        Os_Tick.h
 * @brief       Time base of the cyclic scheduler (1ms SysTick counter).
 *              Implemented in startup_s32g_m7.c, and by the test suite on the host.
 * @project     Autonomous Safety-Supervisor Gateway (SEooC)
 * @standards   ISO 26262-6 ASIL-D
 * @author      norxs-lab
 * @copyright   (c) 2026 norxs Technology LLC. All rights reserved.
 *              Contact: contact@norxs.com | https://www.norxs.com/
 * @license     SPDX-License-Identifier: LicenseRef-norxs-RI-1.0
 * @history
 * Version      Date        Author          Modification
 * 0.10.0       2026-12-22  norxs-lab       Created (time base for deadline supervision)
 * =====================================================================================
 */

#ifndef OS_TICK_H
#define OS_TICK_H

#include "Platform_Types.h"

/**
 * @brief  Milliseconds since the scheduler started, wraps at 2^32.
 * @return Current tick.
 */
extern uint32 Os_GetTickMs(void);

#endif /* OS_TICK_H */
