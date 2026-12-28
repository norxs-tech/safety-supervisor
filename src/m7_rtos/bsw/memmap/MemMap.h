/**
 * =====================================================================================
 * @file        MemMap.h
 * @brief       Memory mapping of AUTOSAR: marks the start and the end of the code, the
 *              constants, the variables and the calibration of a module.
 *
 *              With GCC the linker script tools/s32g_m7_safety.ld assigns the sections by the
 *              names of the files. For a compiler that needs pragmas they belong into the
 *              blocks below.
 *
 *              The file has no include guard, because a module includes it once for each mark:
 *
 *                #define E2E_START_SEC_CODE
 *                #include "MemMap.h"
 *                ... code of the module ...
 *                #define E2E_STOP_SEC_CODE
 *                #include "MemMap.h"
 *
 *              A mark that is missing here ends the build.
 * @project     Autonomous Safety-Supervisor Gateway (SEooC)
 * @standards   ISO 26262-6 ASIL D, AUTOSAR R25-11 SWS_MemMap
 * @author      norxs-lab
 * @copyright   (c) 2026 norxs Technology LLC. All rights reserved.
 *              Contact: contact@norxs.com | https://www.norxs.com/
 * @license     SPDX-License-Identifier: LicenseRef-norxs-RI-1.0
 * =====================================================================================
 */

#define MEMMAP_ERROR

/* ── Code ────────────────────────────────────────────────────────────────────────── */

#ifdef SAFETY_ARBITRATOR_START_SEC_CODE
  #undef SAFETY_ARBITRATOR_START_SEC_CODE
  #undef MEMMAP_ERROR
#endif
#ifdef SAFETY_ARBITRATOR_STOP_SEC_CODE
  #undef SAFETY_ARBITRATOR_STOP_SEC_CODE
  #undef MEMMAP_ERROR
#endif
#ifdef VEHICLE_DYNAMICS_START_SEC_CODE
  #undef VEHICLE_DYNAMICS_START_SEC_CODE
  #undef MEMMAP_ERROR
#endif
#ifdef VEHICLE_DYNAMICS_STOP_SEC_CODE
  #undef VEHICLE_DYNAMICS_STOP_SEC_CODE
  #undef MEMMAP_ERROR
#endif
#ifdef SAFE_STATE_MGR_START_SEC_CODE
  #undef SAFE_STATE_MGR_START_SEC_CODE
  #undef MEMMAP_ERROR
#endif
#ifdef SAFE_STATE_MGR_STOP_SEC_CODE
  #undef SAFE_STATE_MGR_STOP_SEC_CODE
  #undef MEMMAP_ERROR
#endif
#ifdef E2E_START_SEC_CODE
  #undef E2E_START_SEC_CODE
  #undef MEMMAP_ERROR
#endif
#ifdef E2E_STOP_SEC_CODE
  #undef E2E_STOP_SEC_CODE
  #undef MEMMAP_ERROR
#endif
#ifdef IPC_START_SEC_CODE
  #undef IPC_START_SEC_CODE
  #undef MEMMAP_ERROR
#endif
#ifdef IPC_STOP_SEC_CODE
  #undef IPC_STOP_SEC_CODE
  #undef MEMMAP_ERROR
#endif
#ifdef CSM_START_SEC_CODE
  #undef CSM_START_SEC_CODE
  #undef MEMMAP_ERROR
#endif
#ifdef CSM_STOP_SEC_CODE
  #undef CSM_STOP_SEC_CODE
  #undef MEMMAP_ERROR
#endif
#ifdef DEM_START_SEC_CODE
  #undef DEM_START_SEC_CODE
  #undef MEMMAP_ERROR
#endif
#ifdef DEM_STOP_SEC_CODE
  #undef DEM_STOP_SEC_CODE
  #undef MEMMAP_ERROR
#endif
#ifdef WDGM_START_SEC_CODE
  #undef WDGM_START_SEC_CODE
  #undef MEMMAP_ERROR
#endif
#ifdef WDGM_STOP_SEC_CODE
  #undef WDGM_STOP_SEC_CODE
  #undef MEMMAP_ERROR
#endif

/* ── Constants ───────────────────────────────────────────────────────────────────── */

#ifdef E2E_START_SEC_CONST_UNSPECIFIED
  #undef E2E_START_SEC_CONST_UNSPECIFIED
  #undef MEMMAP_ERROR
#endif
#ifdef E2E_STOP_SEC_CONST_UNSPECIFIED
  #undef E2E_STOP_SEC_CONST_UNSPECIFIED
  #undef MEMMAP_ERROR
#endif

/* ── Variables ───────────────────────────────────────────────────────────────────── */

#ifdef SAFETY_ARBITRATOR_START_SEC_VAR_INIT_UNSPECIFIED
  #undef SAFETY_ARBITRATOR_START_SEC_VAR_INIT_UNSPECIFIED
  #undef MEMMAP_ERROR
#endif
#ifdef SAFETY_ARBITRATOR_STOP_SEC_VAR_INIT_UNSPECIFIED
  #undef SAFETY_ARBITRATOR_STOP_SEC_VAR_INIT_UNSPECIFIED
  #undef MEMMAP_ERROR
#endif
#ifdef VEHICLE_DYNAMICS_START_SEC_VAR_INIT_UNSPECIFIED
  #undef VEHICLE_DYNAMICS_START_SEC_VAR_INIT_UNSPECIFIED
  #undef MEMMAP_ERROR
#endif
#ifdef VEHICLE_DYNAMICS_STOP_SEC_VAR_INIT_UNSPECIFIED
  #undef VEHICLE_DYNAMICS_STOP_SEC_VAR_INIT_UNSPECIFIED
  #undef MEMMAP_ERROR
#endif
#ifdef SAFE_STATE_MGR_START_SEC_VAR_INIT_UNSPECIFIED
  #undef SAFE_STATE_MGR_START_SEC_VAR_INIT_UNSPECIFIED
  #undef MEMMAP_ERROR
#endif
#ifdef SAFE_STATE_MGR_STOP_SEC_VAR_INIT_UNSPECIFIED
  #undef SAFE_STATE_MGR_STOP_SEC_VAR_INIT_UNSPECIFIED
  #undef MEMMAP_ERROR
#endif
#ifdef DEM_START_SEC_VAR_INIT_UNSPECIFIED
  #undef DEM_START_SEC_VAR_INIT_UNSPECIFIED
  #undef MEMMAP_ERROR
#endif
#ifdef DEM_STOP_SEC_VAR_INIT_UNSPECIFIED
  #undef DEM_STOP_SEC_VAR_INIT_UNSPECIFIED
  #undef MEMMAP_ERROR
#endif
#ifdef WDGM_START_SEC_VAR_INIT_UNSPECIFIED
  #undef WDGM_START_SEC_VAR_INIT_UNSPECIFIED
  #undef MEMMAP_ERROR
#endif
#ifdef WDGM_STOP_SEC_VAR_INIT_UNSPECIFIED
  #undef WDGM_STOP_SEC_VAR_INIT_UNSPECIFIED
  #undef MEMMAP_ERROR
#endif
#ifdef IPC_START_SEC_VAR_SHARED
  #undef IPC_START_SEC_VAR_SHARED
  #undef MEMMAP_ERROR
#endif
#ifdef IPC_STOP_SEC_VAR_SHARED
  #undef IPC_STOP_SEC_VAR_SHARED
  #undef MEMMAP_ERROR
#endif

/* ── Calibration ─────────────────────────────────────────────────────────────────── */

#ifdef SAFETY_ARBITRATOR_START_SEC_CALIB_32
  #undef SAFETY_ARBITRATOR_START_SEC_CALIB_32
  #undef MEMMAP_ERROR
#endif
#ifdef SAFETY_ARBITRATOR_STOP_SEC_CALIB_32
  #undef SAFETY_ARBITRATOR_STOP_SEC_CALIB_32
  #undef MEMMAP_ERROR
#endif
#ifdef VEHICLE_DYNAMICS_START_SEC_CALIB_32
  #undef VEHICLE_DYNAMICS_START_SEC_CALIB_32
  #undef MEMMAP_ERROR
#endif
#ifdef VEHICLE_DYNAMICS_STOP_SEC_CALIB_32
  #undef VEHICLE_DYNAMICS_STOP_SEC_CALIB_32
  #undef MEMMAP_ERROR
#endif
#ifdef SAFE_STATE_MGR_START_SEC_CALIB_32
  #undef SAFE_STATE_MGR_START_SEC_CALIB_32
  #undef MEMMAP_ERROR
#endif
#ifdef SAFE_STATE_MGR_STOP_SEC_CALIB_32
  #undef SAFE_STATE_MGR_STOP_SEC_CALIB_32
  #undef MEMMAP_ERROR
#endif

#ifdef MEMMAP_ERROR
  #error "MemMap.h: unknown memory section"
#endif
