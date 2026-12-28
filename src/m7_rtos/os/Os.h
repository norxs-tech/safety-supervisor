/**
 * =====================================================================================
 * @file        Os.h
 * @brief       Cyclic scheduler: start sequence, time base, tasks, the lock against
 *              interrupts, and the data cache.
 *
 *              TASK, TerminateTask, SuspendAllInterrupts and ResumeAllInterrupts have the
 *              names and the meaning of an AUTOSAR OS. The generated file Rte.c uses nothing
 *              else, so it also works with the operating system of the integrator.
 * @project     Autonomous Safety-Supervisor Gateway (SEooC)
 * @standards   ISO 26262-6 ASIL D, AUTOSAR R25-11
 * @author      norxs-lab
 * @copyright   (c) 2026 norxs Technology LLC. All rights reserved.
 *              Contact: contact@norxs.com | https://www.norxs.com/
 * @license     SPDX-License-Identifier: LicenseRef-norxs-RI-1.0
 * =====================================================================================
 */

#ifndef OS_H
#define OS_H

#include "Platform_Types.h"

/*=====================================================================================
 * Tasks
 *  A task of this scheduler is a function. It ends when it returns.
 *====================================================================================*/
typedef uint8 StatusType;

#define TASK(Name)          void Os_Task_##Name(void)
#define DeclareTask(Name)   extern void Os_Task_##Name(void)
#define TerminateTask()     ((StatusType)E_OK)

/*=====================================================================================
 * Lock against interrupts
 *====================================================================================*/

/**
 * @brief  Disable all interrupts and keep the state from before the call. Calls can be
 *         nested.
 * @req    SSR-OS-009
 */
extern void SuspendAllInterrupts(void);

/**
 * @brief  Restore the state from before the outermost SuspendAllInterrupts().
 * @req    SSR-OS-009
 */
extern void ResumeAllInterrupts(void);

/*=====================================================================================
 * Data cache of the core, for memory that another core uses as well. Both functions work on
 * whole lines of 32 bytes
 *====================================================================================*/

/** @brief  Write the lines of a memory back, so that the other core sees the new content. */
extern void Os_CleanDCache(const volatile uint8 *Start, uint32 Bytes);

/** @brief  Drop the lines of a memory. The next access reads what the other core has written. */
extern void Os_InvalidateDCache(const volatile uint8 *Start, uint32 Bytes);

/*=====================================================================================
 * Scheduler (called by the start-up file)
 *====================================================================================*/

/**
 * @brief  Start sequence: hardware watchdog, firmware bank, MPU, self-test, crypto service,
 *         IPC, RTE and the init runnables of the components.
 * @return E_OK, or E_NOT_OK if a check has failed. The scheduler must not run then: no
 *         chassis command is written, and the hardware watchdog is not serviced any more.
 *         If it is the watchdog that does not run, no reset follows and the receivers take
 *         their safe state because no command comes (AoU-04).
 * @req    SSR-OS-007, SSR-WDG-005
 */
extern Std_ReturnType Os_Start(void);

/**
 * @brief  Run every task that is due, once. Called in an endless loop.
 * @req    SSR-OS-001
 */
extern void Os_RunDueTasks(void);

/** @brief  Count one millisecond. Called by the interrupt of the SysTick timer. */
extern void Os_IncrementTick(void);

/**
 * @brief  Milliseconds since the start of the scheduler, wraps at 2^32.
 * @return Current tick.
 */
extern uint32 Os_GetTickMs(void);

#endif /* OS_H */
