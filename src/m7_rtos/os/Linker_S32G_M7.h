/**
 * =====================================================================================
 * @file        Linker_S32G_M7.h
 * @brief       Symbols of the linker script tools/s32g_m7_safety.ld, for the start-up file, the
 *              MPU driver and the self-test.
 *
 *              A symbol has a value and no memory of its own. For C the value is the address of
 *              an array; LINKER_VALUE() gives it as a number.
 * @project     Autonomous Safety-Supervisor Gateway (SEooC)
 * @standards   ISO 26262-6 ASIL D, AUTOSAR R25-11
 * @author      norxs-lab
 * @copyright   (c) 2026 norxs Technology LLC. All rights reserved.
 *              Contact: contact@norxs.com | https://www.norxs.com/
 * @license     SPDX-License-Identifier: LicenseRef-norxs-RI-1.0
 * =====================================================================================
 */

#ifndef LINKER_S32G_M7_H
#define LINKER_S32G_M7_H

#include <stdint.h>    /* uintptr_t */
#include "Platform_Types.h"

#define LINKER_VALUE(symbol)        ((uint32)(uintptr_t)(symbol))

/** Words between two symbols. A difference of the pointers is defined only inside one array */
#define LINKER_WORDS(start, end)    ((LINKER_VALUE(end) - LINKER_VALUE(start)) / 4U)

/*=====================================================================================
 * Image and memory of the variables
 *====================================================================================*/
extern const uint32 __isr_vector_start[];
extern const uint32 __stack_top[];
extern volatile uint32 __dtcm_start[];
extern const uint32 __dtcm_end[];
extern const uint32 __data_load_addr[];
extern uint32 __data_start[];
extern const uint32 __data_end[];
extern uint32 __bss_start[];
extern const uint32 __bss_end[];
extern uint32 __sa_bss_start[];
extern const uint32 __sa_bss_end[];
extern uint32 __vd_bss_start[];
extern const uint32 __vd_bss_end[];
extern uint32 __ssm_bss_start[];
extern const uint32 __ssm_bss_end[];

/*=====================================================================================
 * Regions of the MPU: start, and size as a power of two
 *====================================================================================*/
extern const uint8 __mpu_code_base[];
extern const uint8 __mpu_code_log2[];
extern const uint8 __mpu_dtcm_base[];
extern const uint8 __mpu_dtcm_log2[];
extern const uint8 __mpu_standby_base[];
extern const uint8 __mpu_standby_log2[];
extern const uint8 __mpu_shared_base[];
extern const uint8 __mpu_shared_log2[];
extern const uint8 __mpu_hse_base[];
extern const uint8 __mpu_hse_log2[];
extern const uint8 __mpu_calib_base[];
extern const uint8 __mpu_calib_log2[];

/*=====================================================================================
 * Entry point of the image (startup_s32g_m7.c)
 *====================================================================================*/
extern void Reset_Handler(void) __attribute__((noreturn));

#endif /* LINKER_S32G_M7_H */
