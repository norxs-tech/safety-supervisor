/**
 * =====================================================================================
 * @file        startup_s32g_m7.c
 * @brief       Start-up code for the Cortex-M7 of the NXP S32G: everything that needs the
 *              registers of the core. The scheduler itself is in Os.c.
 *
 *              Provides:
 *                1. ARMv7-M vector table (.isr_vector, first section of the image)
 *                2. Reset_Handler: test of the whole DTCM, initial values of the variables
 *                3. main: start sequence, value of the stack guard, SysTick with 1ms,
 *                   endless loop of the scheduler
 *                4. Fault handlers and maintenance of the data cache
 *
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
#include "Csm.h"
#include "Linker_S32G_M7.h"
#include "Sbst_March.h"

/*=====================================================================================
 * ARMv7-M SysTick Registers (ARM DDI 0403E §B3.3)
 *====================================================================================*/
#define SYST_CSR    (*((volatile uint32 *)0xE000E010UL))  /**< Control & Status        */
#define SYST_RVR    (*((volatile uint32 *)0xE000E014UL))  /**< Reload Value            */
#define SYST_CVR    (*((volatile uint32 *)0xE000E018UL))  /**< Current Value           */
#define SYST_CSR_ENABLE_TICKINT_CORECLK   (0x00000007UL)

/*=====================================================================================
 * ARMv7-M Coprocessor Access Control (FPU enable): ARM DDI 0403E §B3.2.20
 *====================================================================================*/
#define SCB_CPACR   (*((volatile uint32 *)0xE000ED88UL))
#define SCB_CPACR_CP10_CP11_FULL          (0x00F00000UL)

/** ARMv7-M Vector Table Offset Register: ARM DDI 0403E §B3.2.5 */
#define SCB_VTOR    (*((volatile uint32 *)0xE000ED08UL))

/** Core clock that the boot firmware has set (AoU-12) */
#ifndef OS_CORE_CLOCK_HZ
#define OS_CORE_CLOCK_HZ    (400000000UL)
#endif
#define OS_TICK_HZ          (1000UL)                      /**< 1ms OS tick             */

/*=====================================================================================
 * Local Prototypes
 *====================================================================================*/
void NMI_Handler(void);
void HardFault_Handler(void);
void MemManage_Handler(void);
void BusFault_Handler(void);
void UsageFault_Handler(void);
void SVC_Handler(void);
void PendSV_Handler(void);
void SysTick_Handler(void);
void Default_Handler(void);
int  main(void) __attribute__((noreturn, no_stack_protector));

static void Os_CopyWords(uint32 * const Target, const uint32 * const Source, uint32 Words);
static void Os_ZeroWords(uint32 * const Target, uint32 Words);

/*=====================================================================================
 * Stack-Smashing Protection (-fstack-protector-strong runtime hooks)
 *  Overrides the newlib stubs: a corrupted canary must drive the hardware safe
 *  state, not spin in _exit(). The compiler inserts the calls and the comparisons with the
 *  guard. main() replaces this first value by a random number of the
 *  HSE. Without the HSE the constant stays; it finds an overwritten stack, but an attacker
 *  knows it.
 *====================================================================================*/
extern uintptr_t __stack_chk_guard;
extern void __stack_chk_fail(void);

uintptr_t __stack_chk_guard = 0xDEADC0DEUL;

void __stack_chk_fail(void)
{
    WdgM_PerformReset();
    for (;;)
    {
        __asm volatile ("wfi");
    }
}

/*=====================================================================================
 * Vector Table: ARMv7-M core exceptions
 *  It has no entries for device interrupts. They stay disabled in the NVIC, as after the
 *  reset; an integrator who needs one extends the table.
 *====================================================================================*/
typedef union
{
    void (*Handler)(void);    /**< Exception handler entry                             */
    const void *Ptr;          /**< Initial stack pointer entry (vector 0)              */
} VectorEntryType;

__attribute__((section(".isr_vector"), used))
static const VectorEntryType Os_VectorTable[16U] =
{
    { .Ptr     = (const void *)__stack_top },   /*  0: Initial SP                      */
    { .Handler = Reset_Handler              },  /*  1: Reset                           */
    { .Handler = NMI_Handler                },  /*  2: NMI                             */
    { .Handler = HardFault_Handler          },  /*  3: HardFault                       */
    { .Handler = MemManage_Handler          },  /*  4: MemManage (MPU violation)       */
    { .Handler = BusFault_Handler           },  /*  5: BusFault                        */
    { .Handler = UsageFault_Handler         },  /*  6: UsageFault                      */
    { .Handler = Default_Handler            },  /*  7: Reserved                        */
    { .Handler = Default_Handler            },  /*  8: Reserved                        */
    { .Handler = Default_Handler            },  /*  9: Reserved                        */
    { .Handler = Default_Handler            },  /* 10: Reserved                        */
    { .Handler = SVC_Handler                },  /* 11: SVCall                          */
    { .Handler = Default_Handler            },  /* 12: DebugMonitor                    */
    { .Handler = Default_Handler            },  /* 13: Reserved                        */
    { .Handler = PendSV_Handler             },  /* 14: PendSV                          */
    { .Handler = SysTick_Handler            }   /* 15: SysTick                         */
};

/*=====================================================================================
 * Reset_Handler: test of the DTCM, initial values of the variables, then main()
 *  The test overwrites the stack as well. The function does not return, so it needs nothing
 *  that it has stored there. tools/check_stack.py checks in the linked image that it reads
 *  nothing from the stack and calls no function before main().
 *====================================================================================*/
void Reset_Handler(void)
{
    /* 0. Enable FPU (CPACR CP10/CP11 full access) BEFORE any other code.
     *    The image is compiled with -mfloat-abi=hard: the compiler may emit FP
     *    instructions (including FP register spills) anywhere, so executing a
     *    single function without this enable would raise UsageFault.
     *    Verified again later by Sbst_Run() (SBST_E_FPU).
     *    Exceptions use the table of this image, whatever the boot firmware has set. */
    SCB_CPACR |= SCB_CPACR_CP10_CP11_FULL;
    SCB_VTOR   = LINKER_VALUE(__isr_vector_start);
    __asm volatile ("dsb 0xF" ::: "memory");
    __asm volatile ("isb 0xF" ::: "memory");

    /* 1. Test the whole DTCM, with the memory of the stack and of all variables. A core with
     *    a faulty memory stays here: no command is written, the receivers take their safe
     *    state (AoU-04), and a watchdog that the boot firmware has started resets the device */
    if (Sbst_March(__dtcm_start, LINKER_WORDS(__dtcm_start, __dtcm_end)) != 0U)
    {
        for (;;)
        {
            __asm volatile ("wfi");
        }
    }

    /* 2. Copy .data from its load address in the image to the DTCM */
    Os_CopyWords(__data_start, __data_load_addr, LINKER_WORDS(__data_start, __data_end));

    /* 3. Zero general .bss */
    Os_ZeroWords(__bss_start, LINKER_WORDS(__bss_start, __bss_end));

    /* 4. Zero the sections of the components */
    Os_ZeroWords(__sa_bss_start,  LINKER_WORDS(__sa_bss_start,  __sa_bss_end));
    Os_ZeroWords(__vd_bss_start,  LINKER_WORDS(__vd_bss_start,  __vd_bss_end));
    Os_ZeroWords(__ssm_bss_start, LINKER_WORDS(__ssm_bss_start, __ssm_bss_end));

    /* 5. Memory barrier before first function call into zeroed regions */
    __asm volatile ("dsb 0xF" ::: "memory");

    (void)main();
}

/*=====================================================================================
 * Exception Handlers: all faults force safe state via watchdog expiry
 *  Rationale: on an unrecoverable core fault, the safest action is to STOP
 *  servicing the SWT so the external hardware path drives actuators to safe state.
 *====================================================================================*/
void NMI_Handler(void)        { WdgM_PerformReset(); for (;;) { __asm volatile ("wfi"); } }
void HardFault_Handler(void)  { WdgM_PerformReset(); for (;;) { __asm volatile ("wfi"); } }
void MemManage_Handler(void)  { WdgM_PerformReset(); for (;;) { __asm volatile ("wfi"); } }
void BusFault_Handler(void)   { WdgM_PerformReset(); for (;;) { __asm volatile ("wfi"); } }
void UsageFault_Handler(void) { WdgM_PerformReset(); for (;;) { __asm volatile ("wfi"); } }
void SVC_Handler(void)        { /* No supervisor calls in bare-metal scheduler */ }
void PendSV_Handler(void)     { /* No context switching in run-to-completion model */ }
void Default_Handler(void)    { WdgM_PerformReset(); for (;;) { __asm volatile ("wfi"); } }

/*=====================================================================================
 * SysTick_Handler: 1ms OS tick
 *====================================================================================*/
void SysTick_Handler(void)
{
    Os_IncrementTick();
}

/*=====================================================================================
 * main: start sequence and endless loop of the scheduler
 *  Without a stack protector: the function changes the guard value.
 *====================================================================================*/
/* cppcheck-suppress misra-c2012-8.7 */
int main(void)
{
    uint32 guard = 0U;

    if (Os_Start() != E_OK)
    {
        for (;;)
        {
            __asm volatile ("wfi");
        }
    }

    if (Csm_GenerateRandom((uint8 *)&guard, (uint32)sizeof(guard)) == CRYPTO_E_OK)
    {
        __stack_chk_guard = guard;
    }

    /* The tick starts last: scheduling begins only after the complete initialization */
    SYST_RVR = (uint32)((OS_CORE_CLOCK_HZ / OS_TICK_HZ) - 1UL);
    SYST_CVR = 0U;
    SYST_CSR = SYST_CSR_ENABLE_TICKINT_CORECLK;

    for (;;)
    {
        Os_RunDueTasks();
        __asm volatile ("wfi");
    }
}

/*=====================================================================================
 * Maintenance of the data cache (ARM DDI 0403E, B2.2)
 *====================================================================================*/
#define SCB_DCCMVAC (*((volatile uint32 *)0xE000EF68UL))  /**< D-cache clean by MVA    */
#define SCB_DCIMVAC (*((volatile uint32 *)0xE000EF5CUL))  /**< D-cache invalidate MVA  */
#define M7_DCACHE_LINE_BYTES   (32UL)

void Os_CleanDCache(const volatile uint8 *Start, uint32 Bytes)
{
    const uint32 end  = (uint32)(uintptr_t)Start + Bytes;
    uint32       line = (uint32)(uintptr_t)Start & ~(M7_DCACHE_LINE_BYTES - 1UL);

    __asm volatile ("dsb 0xF" ::: "memory");
    while (line < end)
    {
        SCB_DCCMVAC = line;
        line += M7_DCACHE_LINE_BYTES;
    }
    __asm volatile ("dsb 0xF" ::: "memory");
    __asm volatile ("isb 0xF" ::: "memory");
}

void Os_InvalidateDCache(const volatile uint8 *Start, uint32 Bytes)
{
    const uint32 end  = (uint32)(uintptr_t)Start + Bytes;
    uint32       line = (uint32)(uintptr_t)Start & ~(M7_DCACHE_LINE_BYTES - 1UL);

    __asm volatile ("dsb 0xF" ::: "memory");
    while (line < end)
    {
        SCB_DCIMVAC = line;
        line += M7_DCACHE_LINE_BYTES;
    }
    __asm volatile ("dsb 0xF" ::: "memory");
    __asm volatile ("isb 0xF" ::: "memory");
}

/*=====================================================================================
 * Word-wise copy / zero helpers (no libc dependency, -ffreestanding)
 *====================================================================================*/
static void Os_CopyWords(uint32 * const Target, const uint32 * const Source, uint32 Words)
{
    uint32 i;

    for (i = 0U; i < Words; i++)
    {
        Target[i] = Source[i];
    }
}

static void Os_ZeroWords(uint32 * const Target, uint32 Words)
{
    uint32 i;

    for (i = 0U; i < Words; i++)
    {
        Target[i] = 0U;
    }
}
