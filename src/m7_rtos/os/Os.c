/**
 * =====================================================================================
 * @file        Os.c
 * @brief       Cyclic scheduler without preemption: tasks run to completion one after the
 *              other. Tasks that are due on the same tick run in this order:
 *
 *                10ms:  Task10ms, the safety chain. Its runnables and their order come from
 *                       autosar/SafetySupervisor.arxml
 *                5ms:   WdgM_MainFunction, supervision and service of the hardware watchdog
 *                100ms: Task100ms, diagnostics
 *
 *              The tick and the next release of each task are stored twice (SafeData.h). With
 *              a flipped bit in one of them the safety chain runs at the latest at its next
 *              activation, stops the vehicle, and the hardware watchdog resets the device.
 * @project     Autonomous Safety-Supervisor Gateway (SEooC)
 * @standards   ISO 26262-6 ASIL D, AUTOSAR R25-11
 * @author      norxs-lab
 * @copyright   (c) 2026 norxs Technology LLC. All rights reserved.
 *              Contact: contact@norxs.com | https://www.norxs.com/
 * @license     SPDX-License-Identifier: LicenseRef-norxs-RI-1.0
 * =====================================================================================
 */

#include "Os.h"
#include "WdgM.h"
#include "Dem.h"
#include "Csm.h"
#include "OtaRollback.h"
#include "Mpu_S32G_M7.h"
#include "Sbst.h"
#include "SafeData.h"
#include "IPC_RingBuffer.h"
#include "Rte_Main.h"

/*=====================================================================================
 * Access to the core. The unit tests put a model of the core in its place (tests/sim_core.c)
 *====================================================================================*/
#ifdef UNIT_TEST_BUILD
extern uint32 SimCore_DisableInterrupts(void);
extern void SimCore_RestoreInterrupts(uint32 Primask);
#define OS_DISABLE_INTERRUPTS()         SimCore_DisableInterrupts()
#define OS_RESTORE_INTERRUPTS(state)    SimCore_RestoreInterrupts(state)
#else
/** @brief Returns PRIMASK from before (ARM DDI 0403E, B1.4.3): 1 with interrupts disabled */
static inline uint32 Os_DisableInterrupts(void)
{
    uint32 primask;

    __asm volatile ("mrs %0, primask" : "=r" (primask));
    __asm volatile ("cpsid i" ::: "memory");
    return primask;
}
#define OS_DISABLE_INTERRUPTS()         Os_DisableInterrupts()
#define OS_RESTORE_INTERRUPTS(state)    __asm volatile ("msr primask, %0" :: "r" (state) : "memory")
#endif

/*=====================================================================================
 * Tasks of the RTE (Rte.c)
 *====================================================================================*/
DeclareTask(Task10ms);
DeclareTask(Task100ms);

#define OS_TASK_CHAIN           (0U)        /**< Task10ms                                */
#define OS_TASK_WDGM            (1U)        /**< WdgM_MainFunction                       */
#define OS_TASK_DIAG            (2U)        /**< Task100ms                               */
#define OS_NUM_TASKS            (3U)

static const uint32 Os_Period_ms[OS_NUM_TASKS] = { 10U, 5U, 100U };

#define OS_HALF_TICK_RANGE      (0x80000000UL)  /**< See Os_IsDue()                      */

/*=====================================================================================
 * Module Variables
 *====================================================================================*/
STATIC_TESTABLE volatile uint32 Os_TickMs;                   /* Written by the SysTick interrupt */
STATIC_TESTABLE volatile uint32 Os_TickMs_Inverse;
STATIC_TESTABLE volatile uint32 Os_Release[OS_NUM_TASKS];    /* Tick of the next activation      */
STATIC_TESTABLE volatile uint32 Os_Release_Inverse[OS_NUM_TASKS];

/* Lock against interrupts */
STATIC_TESTABLE uint32 Os_SuspendDepth;
STATIC_TESTABLE uint32 Os_SavedPrimask;

/*=====================================================================================
 * Lock against interrupts
 *  Interrupts that are enabled before a call show that it is the outermost one. It sets both
 *  variables, so a bit that has flipped before it has no effect. After a flipped bit during
 *  the lock, a few instructions long, the interrupts can stay disabled. The tick stands still
 *  then, no task runs, and the hardware watchdog resets the device.
 *====================================================================================*/
void SuspendAllInterrupts(void)
{
    const uint32 primask = OS_DISABLE_INTERRUPTS();

    if ((primask == 0U) || (Os_SuspendDepth == 0U))
    {
        Os_SavedPrimask = primask;
        Os_SuspendDepth = 0U;
    }
    Os_SuspendDepth++;
}

void ResumeAllInterrupts(void)
{
    const uint32 primask = Os_SavedPrimask;

    Os_SuspendDepth--;
    if (Os_SuspendDepth == 0U)
    {
        OS_RESTORE_INTERRUPTS(primask);
    }
}

/*=====================================================================================
 * Internal: variables that are stored twice
 *====================================================================================*/
static void Os_Store(volatile uint32 * const Value, volatile uint32 * const Inverse, uint32 Source)
{
    SafeData_Store((volatile uint8 *)Value, (volatile uint8 *)Inverse, (const uint8 *)&Source, (uint32)sizeof(uint32));
}

/* After a flipped bit the reset is requested. The safe state manager stops the vehicle until
 * then, because the status of the watchdog manager is not OK any more */
static boolean Os_Load(uint32 * const Target, const volatile uint32 * const Value, const volatile uint32 * const Inverse)
{
    const boolean intact = SafeData_Load((uint8 *)Target, (const volatile uint8 *)Value,
                                         (const volatile uint8 *)Inverse, (uint32)sizeof(uint32));

    if (intact == FALSE)
    {
        (void)Dem_SetEventStatus(DEM_EVENT_DATA_CORRUPTED, DEM_EVENT_STATUS_FAILED);
        WdgM_PerformReset();
    }

    return intact;
}

/*=====================================================================================
 * Time base
 *  With a flipped bit the tick stands still. Os_RunDueTasks() finds it in the same
 *  millisecond and reports it, this function runs in the interrupt.
 *====================================================================================*/
void Os_IncrementTick(void)
{
    uint32 tick;

    if (SafeData_Load((uint8 *)&tick, (const volatile uint8 *)&Os_TickMs,
                      (const volatile uint8 *)&Os_TickMs_Inverse, (uint32)sizeof(uint32)) == TRUE)
    {
        Os_Store(&Os_TickMs, &Os_TickMs_Inverse, tick + 1U);
    }
}

uint32 Os_GetTickMs(void)
{
    return Os_TickMs;
}

/*=====================================================================================
 * Os_Start
 *====================================================================================*/
Std_ReturnType Os_Start(void)
{
    /* 1. Hardware watchdog first. The fault handlers, the bank decision and the self-test
     *    rely on its reset, and an image that hangs in one of the next steps is reset too */
    Std_ReturnType result = WdgM_Init();
    uint32         i;

    if (result == E_OK)
    {
        /* 2. Firmware bank decision, once per boot and before anything else that a faulty
         *    trial image could fail in: after a watchdog reset the previous bank is
         *    selected */
        OTA_RollbackStateMachine_Run();

        /* 3. Program and enable the MPU (freedom from interference, ISO 26262-6 annex D) */
        result = Mpu_Init();

        /* 4. Self-test: vector table and FPU. The memory of this core has been tested by
         *    Reset_Handler() before */
        if (Sbst_Run() != SBST_OK)
        {
            result = E_NOT_OK;
        }
    }

    if (result == E_OK)
    {
        /* 5. Basic software. Without the HSE the services of the Csm refuse every request;
         *    the safety chain does not use them */
        (void)Csm_Init();
        (void)IPC_RingBuffer_Init(IPC_CHANNEL_A53_TO_M7);
        (void)IPC_RingBuffer_Init(IPC_CHANNEL_M7_TO_A53);

        /* 6. RTE and components */
        (void)Rte_Start();
        Rte_Init_Components();

        /* 7. Time. Each task is due for the first time after its period */
        Os_Store(&Os_TickMs, &Os_TickMs_Inverse, 0U);
        for (i = 0U; i < OS_NUM_TASKS; i++)
        {
            Os_Store(&Os_Release[i], &Os_Release_Inverse[i], Os_Period_ms[i]);
        }
    }
    else
    {
        (void)Dem_SetEventStatus(DEM_EVENT_SBST_FAILURE, DEM_EVENT_STATUS_FAILED);
        WdgM_PerformReset();
    }

    return result;
}

/*=====================================================================================
 * Internal: TRUE if a task is due. The next release is then set on the grid of the period
 *  A release is over when it is less than half of the range behind the tick. This is right
 *  across the wrap of the tick as well. If more than one period has elapsed, the activations in
 *  between are lost. They are reported, and the task does not run several times in a row to
 *  catch up. After a flipped bit in its release a task runs at once.
 *====================================================================================*/
static boolean Os_IsDue(uint32 Task, uint32 Now)
{
    boolean due = FALSE;
    uint32  release;
    uint32  missed;

    if (Os_Load(&release, &Os_Release[Task], &Os_Release_Inverse[Task]) == FALSE)
    {
        release = Now;
    }

    if ((Now - release) < OS_HALF_TICK_RANGE)
    {
        missed = (Now - release) / Os_Period_ms[Task];
        if (missed > 0U)
        {
            (void)Dem_SetEventStatus(DEM_EVENT_OS_TASK_OVERRUN, DEM_EVENT_STATUS_PREFAILED);
        }
        Os_Store(&Os_Release[Task], &Os_Release_Inverse[Task], release + ((missed + 1U) * Os_Period_ms[Task]));
        due = TRUE;
    }

    return due;
}

/*=====================================================================================
 * Os_RunDueTasks
 *  The safety chain runs before the watchdog manager. Both are due on the same tick every
 *  10ms; in the other order the first supervision window would close before the first
 *  activation and report a false alive failure at each start.
 *====================================================================================*/
void Os_RunDueTasks(void)
{
    uint32  now;
    boolean chain;
    boolean wdgm;
    boolean diag;

    SuspendAllInterrupts();
    if (Os_Load(&now, &Os_TickMs, &Os_TickMs_Inverse) == FALSE)
    {
        /* The time goes on with the next activation of the safety chain */
        now = Os_Release[OS_TASK_CHAIN];
        Os_Store(&Os_TickMs, &Os_TickMs_Inverse, now);
    }
    ResumeAllInterrupts();

    /* All three before the first task runs: a flipped bit in any of them stops the vehicle in
     * this activation of the safety chain, and the hardware watchdog is not served again */
    chain = Os_IsDue(OS_TASK_CHAIN, now);
    wdgm  = Os_IsDue(OS_TASK_WDGM, now);
    diag  = Os_IsDue(OS_TASK_DIAG, now);

    if (chain == TRUE)
    {
        Os_Task_Task10ms();
    }

    if (wdgm == TRUE)
    {
        WdgM_MainFunction();
    }

    if (diag == TRUE)
    {
        Os_Task_Task100ms();
    }
}
