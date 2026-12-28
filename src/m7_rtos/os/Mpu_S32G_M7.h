/**
 * =====================================================================================
 * @file        Mpu_S32G_M7.h
 * @brief       ARMv7-M PMSAv7 Memory Protection Unit driver: public interface.
 *              Enforces the freedom-from-interference (FFI) memory partitioning
 *              documented in tools/s32g_m7_safety.ld (ISO 26262-6 Annex D, spatial
 *              isolation). With PRIVDEFENA disabled, any access outside the
 *              configured regions raises MemManage: routed to safe state.
 * @project     Autonomous Safety-Supervisor Gateway (SEooC)
 * @standards   ISO 26262-6 ASIL D, AUTOSAR R25-11, ARMv7-M PMSAv7 (ARM DDI 0403E)
 * @author      norxs-lab
 * @copyright   (c) 2026 norxs Technology LLC. All rights reserved.
 *              Contact: contact@norxs.com | https://www.norxs.com/
 * @license     SPDX-License-Identifier: LicenseRef-norxs-RI-1.0
 * =====================================================================================
 */

#ifndef MPU_S32G_M7_H
#define MPU_S32G_M7_H

#include "Platform_Types.h"

/*=====================================================================================
 * API Declarations
 *====================================================================================*/

/**
 * @brief  Configure and enable the Cortex-M7 MPU with the static FFI region map:
 *         R0 code (RX, no-write), R1 DTCM (RW, XN), R2 standby SRAM (RW, XN), R3 memory
 *         shared with the A53 and R4 memory shared with the HSE (RW, XN, non-cacheable,
 *         shareable), R5 calibration (RO, XN), R6 peripheral space (RW, XN, device).
 *         PRIVDEFENA = 0: the default memory map is DISABLED, all accesses outside
 *         these regions fault (strict spatial FFI). HFNMIENA = 0.
 * @return E_OK if the MPU was enabled, E_NOT_OK if it has fewer regions than needed. The
 *         scheduler must not start then.
 * @req    SSR-OS-003 (ISO 26262-6, annex D: freedom from interference, memory)
 */
extern Std_ReturnType Mpu_Init(void);

#endif /* MPU_S32G_M7_H */
