/**
 * =====================================================================================
 * @file        Platform_Types.h
 * @brief       AUTOSAR R25-11 Platform Type Definitions for NXP S32G (ARM Cortex-M7)
 * @project     Autonomous Safety-Supervisor Gateway (SEooC)
 * @standards   ISO 26262-6 ASIL D, AUTOSAR R25-11, UN R155
 * @author      norxs-lab
 * @copyright   (c) 2026 norxs Technology LLC. All rights reserved.
 *              Contact: contact@norxs.com | https://www.norxs.com/
 * @license     SPDX-License-Identifier: LicenseRef-norxs-RI-1.0
 * =====================================================================================
 */

#ifndef PLATFORM_TYPES_H
#define PLATFORM_TYPES_H

/*=====================================================================================
 * AUTOSAR Platform-Independent Type Definitions
 *====================================================================================*/

/* Boolean */
#ifndef TRUE
#define TRUE  (1U)
#endif
#ifndef FALSE
#define FALSE (0U)
#endif

typedef unsigned char         boolean;

/* Unsigned integers */
typedef unsigned char         uint8;
typedef unsigned short        uint16;
typedef unsigned int          uint32;
typedef unsigned long long    uint64;

/* Signed integers */
typedef signed char           sint8;
typedef signed short          sint16;
typedef signed int            sint32;
typedef signed long long      sint64;

/* Floating-point */
typedef float                 float32;
typedef double                float64;

/* AUTOSAR Standard Return Type */
typedef uint8                 Std_ReturnType;
#define E_OK                  ((Std_ReturnType)0x00U)
#define E_NOT_OK              ((Std_ReturnType)0x01U)

/* The modules rely on these widths. A compiler with other ones ends the build here */
_Static_assert((sizeof(uint8) == 1U) && (sizeof(uint16) == 2U) && (sizeof(uint32) == 4U) && (sizeof(uint64) == 8U),
               "Width of the integer types");
_Static_assert((sizeof(float32) == 4U) && (sizeof(float64) == 8U), "Width of the floating-point types");

/* NULL pointer */
#ifndef NULL_PTR
#define NULL_PTR              ((void *)0)
#endif

/*=====================================================================================
 * NXP S32G Specific Memory Attribute Qualifiers
 *====================================================================================*/
#define SHARED_SRAM_ATTR      __attribute__((section(".shared_sram")))  /* with the A53 */
#define HSE_SRAM_ATTR         __attribute__((section(".hse_sram")))     /* with the HSE */

/*=====================================================================================
 * Storage class of variables that a unit test has to change: private in the product,
 * visible to the tests
 *====================================================================================*/
#ifdef UNIT_TEST_BUILD
#define STATIC_TESTABLE
#else
#define STATIC_TESTABLE       static
#endif

#endif /* PLATFORM_TYPES_H */
