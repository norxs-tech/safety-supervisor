/* SPDX-License-Identifier: LicenseRef-norxs-RI-1.0 */
/**
 * =====================================================================================
 * @file        s32g_m7_safety.ld
 * @brief       GNU LD Linker Script: NXP S32G Cortex-M7 Safety Core
 *
 *              Every region of the MEMORY block is one region of the MPU. The script
 *              exports base and size, and Mpu_S32G_M7.c takes them from here, so both
 *              cannot differ. The code, the state and the calibration of each safety
 *              component have sections of their own.
 *
 *              ─────────────────────────────────────────────────────────────────────
 *              Region         Start        Size    Memory           MPU permission
 *              ─────────────────────────────────────────────────────────────────────
 *              SRAM_CODE      0x34100000   256KB   System SRAM      RX
 *              SRAM_CALIB     0x34140000    64KB   System SRAM      R
 *              SRAM_SHARED    0x34150000    32KB   System SRAM      RW, with the A53
 *              SRAM_HSE       0x34158000    32KB   System SRAM      RW, with the HSE
 *              M7_DTCM        0x20000000    64KB   DTCM of the core RW
 *              STANDBY_SRAM   0x24000000    32KB   Standby SRAM     RW
 *              ─────────────────────────────────────────────────────────────────────
 *
 *              Sources: sizes from the data sheet of the S32G2 (NXP, Rev. 8), start of
 *              system and standby SRAM from NXP's Trusted Firmware-A for the S32G, start
 *              of the DTCM from the Technical Reference Manual of the Cortex-M7 (Arm).
 *
 *              The division of the system SRAM is an example. The integrator moves the
 *              four regions to a part that the boot and the other cores leave free. The
 *              example leaves the first megabyte alone, because the boot ROM works at the
 *              start of the system SRAM.
 *
 * @project     Autonomous Safety-Supervisor Gateway (SEooC)
 * @standards   ISO 26262-6 ASIL D, AUTOSAR R25-11, ARMv7-M PMSAv7 (ARM DDI 0403E)
 * @author      norxs-lab
 * @copyright   (c) 2026 norxs Technology LLC. All rights reserved.
 * =====================================================================================
 */

MEMORY
{
    /* Code, constants and the initial values of .data */
    SRAM_CODE    (RX) : ORIGIN = 0x34100000, LENGTH = 256K

    /* Calibration parameters: read only for the core, written by a calibration tool */
    SRAM_CALIB   (R)  : ORIGIN = 0x34140000, LENGTH = 64K

    /* IPC ring buffers, shared with the Cortex-A53, not cached */
    SRAM_SHARED  (RW) : ORIGIN = 0x34150000, LENGTH = 32K

    /* Service descriptors and data of the HSE, not cached */
    SRAM_HSE     (RW) : ORIGIN = 0x34158000, LENGTH = 32K

    /* Stack and variables, reached by this core only over its own port */
    M7_DTCM      (RW) : ORIGIN = 0x20000000, LENGTH = 64K

    /* Not used by the modules of this repository; for the OTA port of the integrator */
    STANDBY_SRAM (RW) : ORIGIN = 0x24000000, LENGTH = 32K
}

/*=====================================================================================
 * Entry Point
 *====================================================================================*/
ENTRY(Reset_Handler)

/*=====================================================================================
 * MPU regions (Mpu_S32G_M7.c)
 *====================================================================================*/
__mpu_code_base    = ORIGIN(SRAM_CODE);
__mpu_code_log2    = LOG2CEIL(LENGTH(SRAM_CODE));
__mpu_calib_base   = ORIGIN(SRAM_CALIB);
__mpu_calib_log2   = LOG2CEIL(LENGTH(SRAM_CALIB));
__mpu_shared_base  = ORIGIN(SRAM_SHARED);
__mpu_shared_log2  = LOG2CEIL(LENGTH(SRAM_SHARED));
__mpu_hse_base     = ORIGIN(SRAM_HSE);
__mpu_hse_log2     = LOG2CEIL(LENGTH(SRAM_HSE));
__mpu_dtcm_base    = ORIGIN(M7_DTCM);
__mpu_dtcm_log2    = LOG2CEIL(LENGTH(M7_DTCM));
__mpu_standby_base = ORIGIN(STANDBY_SRAM);
__mpu_standby_log2 = LOG2CEIL(LENGTH(STANDBY_SRAM));

/* Whole DTCM for the test in Reset_Handler() */
__dtcm_start = ORIGIN(M7_DTCM);
__dtcm_end   = ORIGIN(M7_DTCM) + LENGTH(M7_DTCM);

/* PMSAv7: the size is a power of two, the start a multiple of the size */
ASSERT(LENGTH(SRAM_CODE)    == (1 << __mpu_code_log2)    && (ORIGIN(SRAM_CODE)    % LENGTH(SRAM_CODE))    == 0, "SRAM_CODE is no MPU region")
ASSERT(LENGTH(SRAM_CALIB)   == (1 << __mpu_calib_log2)   && (ORIGIN(SRAM_CALIB)   % LENGTH(SRAM_CALIB))   == 0, "SRAM_CALIB is no MPU region")
ASSERT(LENGTH(SRAM_SHARED)  == (1 << __mpu_shared_log2)  && (ORIGIN(SRAM_SHARED)  % LENGTH(SRAM_SHARED))  == 0, "SRAM_SHARED is no MPU region")
ASSERT(LENGTH(SRAM_HSE)     == (1 << __mpu_hse_log2)     && (ORIGIN(SRAM_HSE)     % LENGTH(SRAM_HSE))     == 0, "SRAM_HSE is no MPU region")
ASSERT(LENGTH(M7_DTCM)      == (1 << __mpu_dtcm_log2)    && (ORIGIN(M7_DTCM)      % LENGTH(M7_DTCM))      == 0, "M7_DTCM is no MPU region")
ASSERT(LENGTH(STANDBY_SRAM) == (1 << __mpu_standby_log2) && (ORIGIN(STANDBY_SRAM) % LENGTH(STANDBY_SRAM)) == 0, "STANDBY_SRAM is no MPU region")

/* An input section goes to the first pattern that fits. The sections of the components
 * therefore stand before the general ones. "SwcSafetyArbitrator.*" covers the names of the
 * object files with and without the suffix ".c" that CMake keeps. */
SECTIONS
{
    /*------------------------------------------------------------------
     * Vector table: start of the image, address for VTOR
     *------------------------------------------------------------------*/
    .vectors :
    {
        __isr_vector_start = .;
        KEEP(*(.isr_vector))
        __isr_vector_end = .;
    } > SRAM_CODE

    /*------------------------------------------------------------------
     * Code of the safety components
     *------------------------------------------------------------------*/
    .safety_arbitrator_code :
    {
        __sa_code_start = .;
        *SwcSafetyArbitrator.*(.text .text.*)
        __sa_code_end = .;
    } > SRAM_CODE

    .vehicle_dynamics_code :
    {
        __vd_code_start = .;
        *SwcVehicleDynamics.*(.text .text.*)
        __vd_code_end = .;
    } > SRAM_CODE

    .safe_state_mgr_code :
    {
        __ssm_code_start = .;
        *SwcSafeStateMgr.*(.text .text.*)
        __ssm_code_end = .;
    } > SRAM_CODE

    /*------------------------------------------------------------------
     * Code of the basic software
     *------------------------------------------------------------------*/
    .bsw_code :
    {
        __bsw_code_start = .;
        */Os.*(.text .text.*)
        */Rte.*(.text .text.*)
        *SafeData.*(.text .text.*)
        *E2E.*(.text .text.*)
        *WdgM.*(.text .text.*)
        *Csm.*(.text .text.*)
        *Csm_Port.*(.text .text.*)
        *Dem.*(.text .text.*)
        *IPC_RingBuffer.*(.text .text.*)
        *IpcHandler.*(.text .text.*)
        *VehicleIo_Port.*(.text .text.*)
        *OtaRollback.*(.text .text.*)
        *OtaRollback_Port.*(.text .text.*)
        __bsw_code_end = .;
    } > SRAM_CODE

    /*------------------------------------------------------------------
     * Calibration. The parameters are "static volatile const", which GCC 13 and later
     * place in .rodata.
     *------------------------------------------------------------------*/
    .safety_arbitrator_calib :
    {
        . = ALIGN(4);
        __sa_calib_start = .;
        *SwcSafetyArbitrator.*(.rodata.SA_Cal_*)
        __sa_calib_end = .;
    } > SRAM_CALIB

    .vehicle_dynamics_calib :
    {
        . = ALIGN(4);
        __vd_calib_start = .;
        *SwcVehicleDynamics.*(.rodata.VD_Cal_*)
        __vd_calib_end = .;
    } > SRAM_CALIB

    .safe_state_mgr_calib :
    {
        . = ALIGN(4);
        __ssm_calib_start = .;
        *SwcSafeStateMgr.*(.rodata.SSM_Cal_*)
        __ssm_calib_end = .;
    } > SRAM_CALIB

    /*------------------------------------------------------------------
     * Remaining code and constants
     *------------------------------------------------------------------*/
    .text :
    {
        *(.text .text.*)
    } > SRAM_CODE

    .rodata :
    {
        . = ALIGN(4);
        *(.rodata .rodata.*)
    } > SRAM_CODE

    /* ARM exception unwind tables of the compiler libraries */
    .ARM.extab : { *(.ARM.extab*) } > SRAM_CODE
    .ARM.exidx : { *(.ARM.exidx*) } > SRAM_CODE

    /*------------------------------------------------------------------
     * Stack: lower end of the DTCM. An overflow leaves the MPU region and raises
     * MemManage. With the stack above the variables it would overwrite them.
     *------------------------------------------------------------------*/
    .stack (NOLOAD) :
    {
        __stack_limit = .;
        . += 0x4000;    /* 16KB, tools/check_stack.py compares it with the need */
        __stack_top = .;
    } > M7_DTCM

    /*------------------------------------------------------------------
     * State of the safety components, zeroed by Reset_Handler
     *------------------------------------------------------------------*/
    .safety_arbitrator_bss (NOLOAD) :
    {
        . = ALIGN(32);
        __sa_bss_start = .;
        *SwcSafetyArbitrator.*(.bss .bss.* COMMON)
        . = ALIGN(32);
        __sa_bss_end = .;
    } > M7_DTCM

    .vehicle_dynamics_bss (NOLOAD) :
    {
        . = ALIGN(32);
        __vd_bss_start = .;
        *SwcVehicleDynamics.*(.bss .bss.* COMMON)
        . = ALIGN(32);
        __vd_bss_end = .;
    } > M7_DTCM

    .safe_state_mgr_bss (NOLOAD) :
    {
        . = ALIGN(32);
        __ssm_bss_start = .;
        *SwcSafeStateMgr.*(.bss .bss.* COMMON)
        . = ALIGN(32);
        __ssm_bss_end = .;
    } > M7_DTCM

    /*------------------------------------------------------------------
     * Remaining variables
     *------------------------------------------------------------------*/
    .data :
    {
        . = ALIGN(4);
        __data_start = .;
        *(.data .data.*)
        . = ALIGN(4);
        __data_end = .;
    } > M7_DTCM AT > SRAM_CODE

    __data_load_addr = LOADADDR(.data);

    .bss (NOLOAD) :
    {
        . = ALIGN(4);
        __bss_start = .;
        *(.bss .bss.* COMMON)
        . = ALIGN(4);
        __bss_end = .;
    } > M7_DTCM

    /*------------------------------------------------------------------
     * Shared memory: not initialized here. IPC_RingBuffer_Init() and Csm.c write it
     * before they read it. KEEP reserves it also in an image that does not use it.
     *------------------------------------------------------------------*/
    .shared_sram (NOLOAD) :
    {
        . = ALIGN(64);
        __shared_sram_start = .;
        KEEP(*(.shared_sram))
        . = ALIGN(64);
        __shared_sram_end = .;
    } > SRAM_SHARED

    .hse_sram (NOLOAD) :
    {
        . = ALIGN(64);
        __hse_sram_start = .;
        KEEP(*(.hse_sram))
        . = ALIGN(64);
        __hse_sram_end = .;
    } > SRAM_HSE

    /*------------------------------------------------------------------
     * No heap. This script does not define the symbol "end": a function that allocates
     * memory needs it, and the image cannot be linked then.
     *------------------------------------------------------------------*/

    /*------------------------------------------------------------------
     * Debug symbols
     *------------------------------------------------------------------*/
    .debug_info     0 : { *(.debug_info) }
    .debug_abbrev   0 : { *(.debug_abbrev) }
    .debug_aranges  0 : { *(.debug_aranges) }
    .debug_line     0 : { *(.debug_line) }
    .debug_str      0 : { *(.debug_str) }
}

/*=====================================================================================
 * A pattern that fits no object file leaves its section empty and puts the content into the
 * general one, without a message. These checks turn that into an error.
 *====================================================================================*/
ASSERT(__isr_vector_end - __isr_vector_start == 16 * 4, "Vector table: not 16 entries")
ASSERT(__isr_vector_start % 128 == 0,                   "Vector table: alignment for VTOR")
ASSERT(__sa_code_end    > __sa_code_start,              "No code of the safety arbitrator")
ASSERT(__vd_code_end    > __vd_code_start,              "No code of the vehicle dynamics")
ASSERT(__ssm_code_end   > __ssm_code_start,             "No code of the safe state manager")
ASSERT(__bsw_code_end   > __bsw_code_start,             "No code of the basic software")
ASSERT(__sa_calib_end   > __sa_calib_start,             "No calibration of the safety arbitrator")
ASSERT(__vd_calib_end   > __vd_calib_start,             "No calibration of the vehicle dynamics")
ASSERT(__ssm_calib_end  > __ssm_calib_start,            "No calibration of the safe state manager")
ASSERT(__sa_bss_end     > __sa_bss_start,               "No state of the safety arbitrator")
ASSERT(__vd_bss_end     > __vd_bss_start,               "No state of the vehicle dynamics")
ASSERT(__ssm_bss_end    > __ssm_bss_start,              "No state of the safe state manager")
ASSERT(__shared_sram_end > __shared_sram_start,         "No ring buffers in the shared memory")
ASSERT(__hse_sram_end   > __hse_sram_start,             "No memory for the HSE")
ASSERT(__stack_limit == ORIGIN(M7_DTCM),                "The stack is not at the start of the DTCM")
