# SPDX-License-Identifier: LicenseRef-norxs-RI-1.0
# (c) 2026 norxs Technology LLC. All rights reserved.

# =====================================================================================
# CMakeLists.txt: Autonomous Safety-Supervisor Gateway (SEooC)
# Top-level build system for NXP S32G dual-core targets:
#   - m7_safety_supervisor   : ARM Cortex-M7 AUTOSAR R25-11 Classic Platform target
#   - a53_idps               : ARM Cortex-A53 firewall library, POSIX (QNX or Linux)
#
# Build Requirements:
#   - GCC ARM Embedded Toolchain (arm-none-eabi-gcc) >= 13.0 for M7
#   - QNX SDP 8.0 / aarch64-unknown-nto-qnx8.0.0-gcc for A53
#   - CMake >= 3.26
#
# Usage: README.md, "Build and test"
#
# @project     Autonomous Safety-Supervisor Gateway (SEooC)
# @standards   ISO 26262-6 ASIL D, AUTOSAR R25-11
# @author      norxs-lab
# @copyright   (c) 2026 norxs Technology LLC. All rights reserved.
# =====================================================================================

cmake_minimum_required(VERSION 3.26 FATAL_ERROR)

project(AutonomousSafetySupervisor
    VERSION 0.12.0
    DESCRIPTION "norxs SEooC Safety-Supervisor Gateway: AUTOSAR R25-11 ASIL D"
    LANGUAGES C
)

# -------------------------------------------------------------------------------------
# Common Compile Flags
# -------------------------------------------------------------------------------------
set(COMMON_C_FLAGS
    -std=c11
    -Wall
    -Wextra
    -Wpedantic
    -Wmissing-prototypes
    -Wstrict-prototypes
    -Wundef
    -Wcast-qual
    -Wconversion
    -Wvla               # Every array has a fixed size
    -Wunused-macros     # In the .c files
    -Werror             # Treat all warnings as errors (ASIL D requirement)
    -fno-common         # Prevent common symbol merging (spatial isolation)
    -fstack-usage       # Emit .su files for the check of the stack frames
    -ffunction-sections # Enable dead code elimination
    -fdata-sections
)

# -------------------------------------------------------------------------------------
# M7 Cortex Safety Core Target
# -------------------------------------------------------------------------------------
if(NORXS_TARGET STREQUAL "M7" OR NOT DEFINED NORXS_TARGET)

    add_executable(m7_safety_supervisor)
    set_target_properties(m7_safety_supervisor PROPERTIES SUFFIX ".elf")

    target_sources(m7_safety_supervisor PRIVATE
        # BSW
        src/m7_rtos/bsw/safedata/SafeData.c
        src/m7_rtos/bsw/e2e/E2E.c
        src/m7_rtos/bsw/wdgm/WdgM.c
        src/m7_rtos/bsw/csm/Csm.c
        src/m7_rtos/bsw/csm/Csm_Port.c
        src/m7_rtos/bsw/dem/Dem.c
        src/m7_rtos/bsw/OtaRollback.c
        src/m7_rtos/bsw/OtaRollback_Port.c

        # CDD
        src/m7_rtos/cdd/ipc_ringbuffer/IPC_RingBuffer.c
        src/m7_rtos/cdd/ipc_handler/IpcHandler.c
        src/m7_rtos/cdd/vehicle_io/VehicleIo_Port.c

        # OS: startup, MPU, self-test, cyclic scheduler
        src/m7_rtos/os/startup_s32g_m7.c
        src/m7_rtos/os/Mpu_S32G_M7.c
        src/m7_rtos/os/Os.c
        src/m7_rtos/os/Sbst.c

        # RTE, generated from autosar/SafetySupervisor.arxml
        src/m7_rtos/rte/Rte.c

        # SWC
        src/m7_rtos/swc/swc_safety_arbitrator/SwcSafetyArbitrator.c
        src/m7_rtos/swc/swc_vehicle_dynamics/SwcVehicleDynamics.c
        src/m7_rtos/swc/swc_safe_state_mgr/SwcSafeStateMgr.c
    )

    target_include_directories(m7_safety_supervisor PRIVATE
        include/types
        src/m7_rtos/bsw
        src/m7_rtos/bsw/safedata
        src/m7_rtos/bsw/e2e
        src/m7_rtos/bsw/dem
        src/m7_rtos/bsw/wdgm
        src/m7_rtos/bsw/csm
        src/m7_rtos/bsw/memmap
        src/m7_rtos/cdd/ipc_ringbuffer
        src/m7_rtos/rte
        src/m7_rtos/swc/swc_vehicle_dynamics
        src/m7_rtos/os
    )

    target_compile_options(m7_safety_supervisor PRIVATE
        ${COMMON_C_FLAGS}
        # ARM Cortex-M7 specific flags
        -mcpu=cortex-m7
        -mthumb
        -mfpu=fpv5-d16
        -mfloat-abi=hard
        # ASIL D hardening
        -fno-exceptions
        -fno-unwind-tables
        -fno-asynchronous-unwind-tables
        -ffreestanding
        -fno-builtin
        # Stack protection
        -fstack-protector-strong
        # Optimization: balanced speed/size for real-time
        -O2
        # MISRA C:2023 compliance helpers
        -Wdouble-promotion
        -Wfloat-equal
        -Wnull-dereference
        -Wshadow
        -Wredundant-decls
        # AUTOSAR compliance
        -DAUTOSAR_R25_11
        -DISO_26262_ASIL_D
        -DNXP_S32G
    )

    target_link_options(m7_safety_supervisor PRIVATE
        -T${CMAKE_SOURCE_DIR}/tools/s32g_m7_safety.ld
        -mcpu=cortex-m7
        -mthumb
        -mfpu=fpv5-d16
        -mfloat-abi=hard
        -nostartfiles
        --specs=nosys.specs   # newlib syscall stubs (_exit, _sbrk, ...) for libm/SSP
        -Wl,--gc-sections
        -Wl,-Map=${CMAKE_BINARY_DIR}/m7_safety_supervisor.map
        -Wl,--print-memory-usage
        -Wl,--no-warn-rwx-segments
    )

    # libm for sqrtf / atanf, must follow object files in link order
    target_link_libraries(m7_safety_supervisor PRIVATE m)

    # Generate HEX and BIN outputs for flash programming
    add_custom_command(TARGET m7_safety_supervisor POST_BUILD
        COMMAND ${CMAKE_OBJCOPY} -O ihex
            $<TARGET_FILE:m7_safety_supervisor>
            ${CMAKE_BINARY_DIR}/m7_safety_supervisor.hex
        COMMAND ${CMAKE_OBJCOPY} -O binary
            $<TARGET_FILE:m7_safety_supervisor>
            ${CMAKE_BINARY_DIR}/m7_safety_supervisor.bin
        COMMAND ${CMAKE_SIZE} --format=berkeley
            $<TARGET_FILE:m7_safety_supervisor>
        COMMENT "Generating HEX/BIN for NXP S32G flash programming"
    )

endif()

# -------------------------------------------------------------------------------------
# A53 SOME/IP Firewall Library (linked into the integrator's network process, together
# with the A53 ports of the IPC driver and the HSE service)
# -------------------------------------------------------------------------------------
if(NORXS_TARGET STREQUAL "A53")

    add_library(a53_idps STATIC)

    target_sources(a53_idps PRIVATE
        src/qnx_a53/app_idps/app_idps.c
    )

    target_include_directories(a53_idps PUBLIC
        src/qnx_a53/app_idps
    )

    target_include_directories(a53_idps PRIVATE
        include/types
        src/m7_rtos/bsw/csm
        src/m7_rtos/cdd/ipc_ringbuffer
    )

    target_compile_options(a53_idps PRIVATE
        ${COMMON_C_FLAGS}
        -march=armv8-a
        -mtune=cortex-a53
        -O2
        -DQNX_TARGET
        -D_POSIX_C_SOURCE=200809L   # clock_gettime with -std=c11
        -DUN_R155_COMPLIANCE
    )

    target_link_libraries(a53_idps PUBLIC
        pthread
    )

endif()

# -------------------------------------------------------------------------------------
# Unit Test Target (host-native, for CI pipeline)
# -------------------------------------------------------------------------------------
if(NORXS_TARGET STREQUAL "TEST")

    enable_testing()

    add_executable(unit_tests
        src/m7_rtos/bsw/safedata/SafeData.c
        src/m7_rtos/bsw/e2e/E2E.c
        src/m7_rtos/bsw/wdgm/WdgM.c
        src/m7_rtos/bsw/csm/Csm.c
        src/m7_rtos/bsw/dem/Dem.c
        src/m7_rtos/bsw/OtaRollback.c
        src/m7_rtos/cdd/ipc_ringbuffer/IPC_RingBuffer.c
        src/m7_rtos/cdd/ipc_handler/IpcHandler.c
        src/m7_rtos/os/Os.c
        src/m7_rtos/os/Sbst.c
        src/m7_rtos/rte/Rte.c
        src/m7_rtos/swc/swc_safety_arbitrator/SwcSafetyArbitrator.c
        src/m7_rtos/swc/swc_vehicle_dynamics/SwcVehicleDynamics.c
        src/m7_rtos/swc/swc_safe_state_mgr/SwcSafeStateMgr.c
        src/qnx_a53/app_idps/app_idps.c
        tests/sim_core.c
        tests/sim_hse.c
        tests/sim_network.c
        tests/sim_swt.c
        tests/sim_vehicle.c
        tests/test_arbitrator.c
        tests/test_chain.c
        tests/test_csm.c
        tests/test_dem.c
        tests/test_dynamics.c
        tests/test_e2e.c
        tests/test_idps.c
        tests/test_ipc.c
        tests/test_main.c
        tests/test_ota.c
        tests/test_rte.c
        tests/test_safe_state.c
        tests/test_sbst.c
        tests/test_scheduler.c
        tests/test_support.c
        tests/test_wdgm.c
    )

    target_include_directories(unit_tests PRIVATE
        include/types
        src/m7_rtos/bsw
        src/m7_rtos/bsw/safedata
        src/m7_rtos/bsw/csm
        src/m7_rtos/bsw/e2e
        src/m7_rtos/bsw/wdgm
        src/m7_rtos/bsw/dem
        src/m7_rtos/bsw/memmap
        src/m7_rtos/cdd/ipc_ringbuffer
        src/m7_rtos/os
        src/m7_rtos/rte
        src/m7_rtos/swc/swc_vehicle_dynamics
        src/qnx_a53/app_idps
        tests
    )

    target_compile_options(unit_tests PRIVATE
        -std=c11
        -O0
        -g3
        -Wall
        -Wextra
        -fsanitize=address,undefined
        -fno-sanitize-recover=all   # a finding ends the test
        -DUNIT_TEST_BUILD
        -D_POSIX_C_SOURCE=200809L   # clock_gettime with -std=c11
    )

    # Both without the sanitizers: their checks would be counted as decisions of the program
    option(NORXS_COVERAGE "Instrument unit tests for line and branch coverage" OFF)
    if(NORXS_COVERAGE)
        target_compile_options(unit_tests PRIVATE --coverage -fno-sanitize=all)
        target_link_options(unit_tests PRIVATE --coverage)
    endif()

    option(NORXS_MCDC "Instrument unit tests for MC/DC, needs GCC 14" OFF)
    if(NORXS_MCDC)
        target_compile_options(unit_tests PRIVATE --coverage -fcondition-coverage -fno-sanitize=all)
        target_link_options(unit_tests PRIVATE --coverage)
    endif()

    target_link_options(unit_tests PRIVATE
        -fsanitize=address,undefined
    )
    target_link_libraries(unit_tests PRIVATE m pthread)

    add_test(NAME crc16_ccitt_kat_test     COMMAND unit_tests --crc-kat)
    add_test(NAME e2e_profile5_test        COMMAND unit_tests --e2e-p5)
    add_test(NAME e2e_profile22_test       COMMAND unit_tests --e2e-p22)
    add_test(NAME e2e_null_rejection_test  COMMAND unit_tests --e2e-null)
    add_test(NAME ipc_ringbuffer_test      COMMAND unit_tests --ipc)
    add_test(NAME safe_data_test           COMMAND unit_tests --safedata)
    add_test(NAME wdgm_supervision_test    COMMAND unit_tests --wdgm)
    add_test(NAME dem_diagnostics_test     COMMAND unit_tests --dem)
    add_test(NAME sbst_ram_march_test      COMMAND unit_tests --sbst)
    add_test(NAME rte_ports_test           COMMAND unit_tests --rte)
    add_test(NAME vehicle_dynamics_test    COMMAND unit_tests --dynamics)
    add_test(NAME safety_arbitrator_test   COMMAND unit_tests --arbitrator)
    add_test(NAME safe_state_mgr_test      COMMAND unit_tests --safestate)
    add_test(NAME scheduler_test           COMMAND unit_tests --os)
    add_test(NAME safety_chain_test        COMMAND unit_tests --chain)
    add_test(NAME ota_rollback_test        COMMAND unit_tests --ota)
    add_test(NAME idps_firewall_test       COMMAND unit_tests --idps)
    add_test(NAME csm_hse_test             COMMAND unit_tests --csm)

    # The figures of the README have to agree with the output of the components, and the RTE
    # with the ARXML file.
    find_package(Python3 COMPONENTS Interpreter)
    if(Python3_Interpreter_FOUND)
        add_test(NAME rte_is_generated
            COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/tools/generate_rte.py --check)
        add_test(NAME rte_generator_test
            COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_generate_rte.py)
        add_test(NAME readme_figures
            COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/tools/plot_results.py
                    --run $<TARGET_FILE:unit_tests>)
    endif()

endif()
