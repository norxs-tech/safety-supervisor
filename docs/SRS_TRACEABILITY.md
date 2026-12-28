# Software Safety Requirements & Traceability Matrix

**Document:** ASS-SEooC-SRS-001, version 0.12.0, 2026-12-28 \
**Scope:** software safety requirements (ISO 26262-6:2018, clause 6) and their verification (clauses 9
to 11) for the Cortex-M7 \
**Source:** safety goals of the [hazard analysis](HARA_ASS_SEooC_001.md)

Legend: Verification: **UT** unit test (ctest case, ASan+UBSan), **SA** static
analysis (cppcheck with its MISRA rules), **BLD** build-time gate (`-Werror`, linker,
check of the linked image), **REV** review of the source. CI job names refer to
`.github/workflows/ci.yml`.

## 1. End-to-End Protection (BSW/E2E)

| Req ID | Requirement (shall…) | ASIL | Implementation | Verification | CI Job |
|---|---|---|---|---|---|
| SSR-E2E-001 | Compute CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF) bit-exact to the public reference vector `"123456789" → 0x29B1` | D | `E2E.c::E2E_CRC16_CCITT` (ROM table) | UT `crc16_ccitt_kat_test` | unit-tests |
| SSR-E2E-002 | Detect any single-bit corruption in a Profile 5 protected frame (payload or CRC field) | D | `E2E_P5Protect/Check` | UT `e2e_profile5_test` (every bit of a 16-byte frame) | unit-tests |
| SSR-E2E-003 | Reject frames whose length differs from the configured DataLength | D | `E2E_P5Protect/Check` guards | UT `e2e_profile5_test` | unit-tests |
| SSR-E2E-004 | Detect any single-bit corruption and counter anomalies on Profile 22 frames (4-bit counter, DataID list) | D | `E2E_P22Protect/Check` | UT `e2e_profile22_test` (every bit of an 8-byte frame) | unit-tests |
| SSR-E2E-005 | Reject NULL Config/State/Data/Status without dereferencing any output pointer (CERT EXP34-C) | D | guard ordering in `E2E_P5Check`/`E2E_P22Check` | UT `e2e_null_rejection_test` under ASan | unit-tests |
| SSR-E2E-006 | Produce the wire format of AUTOSAR PRS_E2EProtocol for Profile 5 and Profile 22, bit-exact to the example vectors of the specification | D | `E2E.c` | UT `e2e_profile5_test`, `e2e_profile22_test` | unit-tests |
| SSR-E2E-007 | Detect repetition and loss, and re-synchronize with the next frame whose CRC is correct | D | `E2E_StatusFromDelta` | UT `e2e_profile5_test`, `e2e_profile22_test` | unit-tests |

## 2. Inter-Core IPC (CDD/IPC_RingBuffer, CDD/IpcHandler)

| Req ID | Requirement | ASIL | Implementation | Verification | CI Job |
|---|---|---|---|---|---|
| SSR-IPC-001 | Deliver frames producer→consumer unmodified, accepted only after an E2E Profile 5 check over every field of the frame | D | `IPC_RingBuffer_Write/Read` + `ProtectFrame` | UT `ipc_ringbuffer_test` (round-trip, payload compare, corrupted payload) | unit-tests |
| SSR-IPC-002 | Return `IPC_E_EMPTY` on empty ring and `IPC_E_FULL` at capacity; never overwrite unread frames | D | free-running index full/empty checks | UT `ipc_ringbuffer_test` (boundary cases) | unit-tests |
| SSR-IPC-003 | Reject invalid channel IDs and NULL frame pointers | D | parameter guards | UT `ipc_ringbuffer_test` | unit-tests |
| SSR-IPC-004 | Place IPC buffers in non-cacheable Shared SRAM visible to both cores; maintain cache coherency by explicit clean/invalidate, a frame before its index | D | `SHARED_SRAM_ATTR` placement; `Os_CleanDCache`, `Os_InvalidateDCache`; MPU region 3 non-cacheable | UT `ipc_ringbuffer_test` (order of the calls); BLD (map file: 3328B in SHARED_SRAM) + REV | unit-tests, build-m7 |
| SSR-IPC-005 | Discard frames that fail the check without blocking the channel, and record two of them in a row as `DEM_EVENT_IPC_E2E_ERROR` | D | `IPC_RingBuffer_Read`, `IpcHandler_Run10ms` | UT `ipc_ringbuffer_test`, `safety_chain_test` | unit-tests |
| SSR-IPC-006 | Accept the frame after a single lost one; report repeated frames and larger gaps; reject frames of the other channel (Data ID per channel) | D | `IPC_CheckFrame`, `IPC_MAX_DELTA_COUNTER` | UT `ipc_ringbuffer_test` | unit-tests |
| SSR-IPC-007 | After a flipped bit in an index or a counter accept no old frame and no frame twice, lose one frame at most, and be in step with the next one | D | distance check in `IPC_RingBuffer_Read` (`IPC_E_INDEX`), slot marked as read | UT `ipc_ringbuffer_test`, `safety_chain_test` (every bit of indices, counters and slot) | unit-tests |
| SSR-IPC-008 | Read one ring buffer of frames per cycle at most, pass on the last valid command, and record a ring that is full in two cycles in a row as `DEM_EVENT_IPC_BUFFER_OVERFLOW` | D | `IpcHandler_Run10ms` | UT `safety_chain_test` | unit-tests |

## 3. Watchdog Supervision (BSW/WdgM)

| Req ID | Requirement | ASIL | Implementation | Verification | CI Job |
|---|---|---|---|---|---|
| SSR-WDG-001 | Detect missing and surplus alive indications of any supervised entity within one 10 ms window and set local + global status FAILED | D | `WdgM_MainFunction` alive evaluation | UT `wdgm_supervision_test` | unit-tests |
| SSR-WDG-002 | Detect a runnable that takes longer than its deadline (IPC 3 ms, vehicle dynamics 5 ms, arbitrator 8 ms, safe state manager 9 ms) and a safety chain that takes longer than 9 ms, on the OS tick; set the local status EXPIRED until the next reset | D | `WdgM_CheckpointReached` deadline check | UT `wdgm_supervision_test` (each limit, exact to the millisecond) | unit-tests |
| SSR-WDG-003 | Service the hardware SWT only while the global status is OK, so that it resets the device after a failure | D | SWT service gating in `WdgM_MainFunction` | UT `wdgm_supervision_test` (model of the SWT, reset 50 ms after the last service) | unit-tests |
| SSR-WDG-004 | Reject checkpoints that do not belong to the reporting entity, without any effect on the supervision | D | `WdgM_CheckpointConfig` lookup | UT `wdgm_supervision_test` | unit-tests |
| SSR-WDG-005 | Start the SWT with a timeout of 50 ms and lock its setting before any other step of the start; refuse the start if it does not run with this setting | D | `WdgM_StartHardwareWatchdog`, `Os_Start` | UT `wdgm_supervision_test`, `scheduler_test` | unit-tests |
| SSR-WDG-006 | Supervise the order of all checkpoints of the safety chain. After a wrong one no command of the driving function leaves the cycle, and the device is reset | D | `WdgM_CheckpointConfig` graph; `SSM_Run10ms` reads the global status | UT `wdgm_supervision_test` (every pair of checkpoints), `safe_state_mgr_test` | unit-tests |

## 4. Diagnostics (BSW/DEM)

| Req ID | Requirement | ASIL | Implementation | Verification | CI Job |
|---|---|---|---|---|---|
| SSR-DEM-001 | Confirm a DTC only after the configured debounce threshold of PREFAILED reports | B | counter-based debouncing in `Dem_SetEventStatus` | UT `dem_diagnostics_test` | unit-tests |
| SSR-DEM-002 | Maintain the UDS status bits of ISO 14229-1, annex D (testFailed, pendingDTC, confirmedDTC) and expose them for service $19 | B | `Dem_GetEventUdsStatus` | UT `dem_diagnostics_test` | unit-tests |
| SSR-DEM-003 | Reject unknown event IDs and undefined status values without mutating event state | B | validation-before-mutation in `Dem_SetEventStatus` | UT `dem_diagnostics_test` (undefined status values) | unit-tests |
| SSR-DEM-004 | Keep the first freeze frame of a failure until the event has passed again, and return it for service $19 | B | `Dem_SetFreezeFrameData`, `Dem_GetFreezeFrameData` | UT `dem_diagnostics_test`, `safety_arbitrator_test` (content) | unit-tests |

## 5. OS Layer: Startup, Scheduling, FFI (os/)

| Req ID | Requirement | ASIL | Implementation | Verification | CI Job |
|---|---|---|---|---|---|
| SSR-OS-001 | Establish a valid C runtime before main(): enable FPU (hard-float ABI prerequisite), copy .data, zero .bss including all MPU-isolated NOLOAD SWC sections | D | `Reset_Handler` | BLD (link, entry symbol) + SBST FPU/vector checks | build-m7 |
| SSR-OS-002 | Execute the 10 ms safety chain (sensors→IPC→VD→SA→SSM→actuators) run-to-completion in fixed order; worst-case fault reaction ≤ FTTI 20 ms | D | `Task10ms` in `Rte.c`, order from the ARXML file; non-preemptive scheduler `Os.c` | UT `scheduler_test`, `safety_chain_test`; at run time SSR-WDG-002 (chain ≤ 9 ms) | unit-tests |
| SSR-OS-003 | Enforce spatial FFI: no write to code memory, no execution from RAM, faults on access outside the defined map | D | `Mpu_Init` (PRIVDEFENA=0, 7 PMSAv7 regions); MemManage→reset by the watchdog | REV + BLD (region map from the .ld file) + SA | build-m7, misra-lint |
| SSR-OS-004 | Test every word of the DTCM after each reset, before a variable or the stack is used; find stuck-at, transition, address and coupling faults of two bits, inside a word as well; a failed test shall prevent the start | D | `Sbst_March.h`, called by `Reset_Handler` | UT `sbst_ram_march_test` (each kind of fault); BLD (`check_stack.py`: the reset handler reads nothing from the stack) | unit-tests, stack-analysis |
| SSR-OS-005 | Verify vector table integrity and FPU enablement at startup | D | `Sbst_Run` | UT `sbst_ram_march_test` (every bit of the first two vectors) | unit-tests |
| SSR-OS-006 | Detect missed task activations (overrun) and report `DEM_EVENT_OS_TASK_OVERRUN`; re-synchronize the schedule without activation bursts | D | `Os_IsDue` | UT `scheduler_test` (also across the wrap of the tick) | unit-tests |
| SSR-OS-007 | Route all core faults (HardFault/MemManage/BusFault/UsageFault/stack-canary) and a refused start to the reset by the hardware watchdog; write no chassis command until then | D | fault handlers + `__stack_chk_fail` override; `Os_Start` | UT `scheduler_test` (refused start); REV (fault handlers) | unit-tests, build-m7 |
| SSR-OS-008 | Prohibit dynamic memory allocation and recursion; the largest need of stack, nested exceptions included, shall fit into the stack of 16,384 bytes | D | linker script without a heap; `-fstack-usage` | BLD (`tools/check_stack.py` and list of the functions in the linked image; scan of the source) | stack-analysis, compliance-scan |
| SSR-OS-009 | Lock out interrupts while data of a port or the time is written or read. Calls can be nested; a flipped bit in the lock between two calls has no effect, and one during a call leads at most to the reset | D | `SuspendAllInterrupts`, `ResumeAllInterrupts` | UT `rte_ports_test` (interrupt before every byte of an access), `scheduler_test` | unit-tests |
| SSR-OS-010 | Notice a flipped bit in the tick or in a next activation within one millisecond, stop the vehicle and let the hardware watchdog reset the device | D | `Os_Load`, `Os_RunDueTasks` | UT `scheduler_test` (every bit in every millisecond of a cycle) | unit-tests |

## 6. Safety Software Components (SWC)

| Req ID | Requirement | ASIL | Implementation | Verification | CI Job |
|---|---|---|---|---|---|
| SSR-SWC-001 | Never pass on a steering angle above the limit of speed and friction, also not at high speed; enter the safe state at the second violation in a row, and return the steering from the last permitted angle to zero without a step | D | `SwcSafetyArbitrator.c` steps 3 and 4, `SwcSafeStateMgr.c` | UT `safety_arbitrator_test`, `safe_state_mgr_test` | unit-tests |
| SSR-SWC-002 | Reject AI commands, sensor and friction values that are NaN or infinite | D | `SA_IsFiniteF32`, `VD_ReadSample`, `VD_ReadRoadFriction` | UT `safety_arbitrator_test`, `vehicle_dynamics_test` | unit-tests |
| SSR-SWC-003 | Reject yaw rate, acceleration and autonomy level outside their bounds in the same cycle | D | `SwcSafetyArbitrator.c` steps 2 and 3 | UT `safety_arbitrator_test` | unit-tests |
| SSR-SWC-004 | Brake and return the steering to zero in the safe state, and hold the brake at standstill. Standstill shall need valid sensors | D | `SwcSafeStateMgr.c` | UT `safe_state_mgr_test`, `safety_chain_test` (stop from 30 m/s) | unit-tests |
| SSR-SWC-005 | Release no AI command without valid sensor data; keep a sensor fault as long as it lasts; use a sample in the cycle in which it arrives and in the next one | D | `SwcVehicleDynamics.c` | UT `vehicle_dynamics_test` | unit-tests |
| SSR-SWC-006 | Accept an estimate of the available road friction only as a finite value above 0 and up to 1.0, and use it for 100 ms; without it use the friction in use, not below 0.10 | D | `VD_ReadRoadFriction`, `SA_MaxLateralAccel_mps2` | UT `safety_arbitrator_test`, `vehicle_dynamics_test` | unit-tests |
| SSR-SWC-007 | Use a command in the cycle in which it arrives and in the next one; without a new one begin the stop with the third cycle, 21 to 30 ms after the last command | D | `SA_ReadCommand` | UT `safety_arbitrator_test`, `safety_chain_test` (every point in time of a cycle) | unit-tests |
| SSR-SWC-008 | Start in the safe state. End the safe state only with a request of the integrator, in a cycle in which the command and the state of the vehicle are in order; drop a request in any other cycle | D | `SA_IsReleaseRequested`, `SA_Init`, `SSM_Init` | UT `safety_arbitrator_test` | unit-tests |
| SSR-SWC-009 | Have one sender of chassis commands. It shall begin the safe state also without the arbitrator: when its result is missing, when the watchdog manager reports a failure, and after a flipped bit | D | `SwcSafeStateMgr.c` step 2 | UT `safe_state_mgr_test` | unit-tests |

## 7. Data Integrity and Interfaces (SafeData, RTE)

| Req ID | Requirement | ASIL | Implementation | Verification | CI Job |
|---|---|---|---|---|---|
| SSR-PLT-001 | Store every variable of the safety chain, of the scheduler and of the watchdog manager twice, as value and bitwise inverse. Refuse a value with a flipped bit and one that was never stored | D | `SafeData.c` | UT `safe_data_test`, `safety_chain_test` (one flipped bit before every access of a cycle); BLD (`tools/check_variables.py`: every variable of the image) | unit-tests, stack-analysis |
| SSR-RTE-001 | Give a receiver either the complete old or the complete new value of a port, also if an interrupt comes during the access | D | `Rte.c` with the lock of SSR-OS-009 | UT `rte_ports_test` | unit-tests |
| SSR-RTE-002 | Show with an update flag whether a value has come since the last read, and refuse a value or a mode with a flipped bit | D | `Rte_IsUpdated_*`, `Rte_Read_*`, `Rte_Mode_*` | UT `rte_ports_test` | unit-tests |
| SSR-RTE-003 | Agree with the component description: ports, types, initial values, modes, and the order of the runnables come from `autosar/SafetySupervisor.arxml` only | D | `tools/generate_rte.py` | UT `rte_is_generated`, `rte_generator_test` (refuses every element and setting that it does not support) | unit-tests |

## 8. Security & OTA (BSW/Csm, OtaRollback, app_idps)

| Req ID | Requirement | ASIL | Implementation | Verification | CI Job |
|---|---|---|---|---|---|
| SSR-SEC-001 | Authenticate chassis-bound frames with CMAC-AES-128 via the HSE; report MAC failures to DEM; never take a late answer of the HSE for the answer to the next request | D | `Csm.c`, HSE service descriptors | UT `csm_hse_test` (model of the HSE); HIL with the HSE by the integrator | unit-tests |
| SSR-SEC-002 | Start a new firmware only after a request of the update service and when the port reports a valid signature; commit it after 25 boots; return to the previous bank after a watchdog reset, also when the new firmware fails before its scheduler starts (UN R156) | B | `OtaRollback.c`; signature check in the integrator's port | UT `ota_rollback_test`; HIL for the port by the integrator | unit-tests |
| SSR-SEC-003 | Forward an AI command only with a valid MAC; drop unknown services, wrong lengths and datagrams above the rate limit of the service (200 per second for AI commands, 10 for the others, bursts of 20); use the entry of a silent sender again; keep the limit when the clock fails, and drop every datagram when the lock of the module fails (UN R155) | D | `app_idps.c` | UT `idps_firewall_test` | unit-tests |

## Coverage of the modules with unit tests

| Metric | Value | Gate |
|---|---|---|
| Line coverage (all modules with unit tests) | 100 % | ≥ 99 % (`unit-tests` job, gcovr) |
| Function coverage | 100 % | reported |
| Branch coverage | 99.6 % | reported |
| MC/DC, decisions with several conditions | 139 of 139 conditions | 100 % (`mcdc` job, `tools/check_mcdc.py`) |
| Decisions with one condition, true and false | 204 of 207 | the others are listed in [COVERAGE_DEVIATIONS.md](COVERAGE_DEVIATIONS.md) |
| Conditions replaced by true and by false | 715 of 716 noticed | the other one is listed in the same record (`test-strength` job, `tools/mutate.py`) |

## Tasks of the integrator

| Task | Requirement |
|---|---|
| Test the services of the HSE and the OTA port on the target | SSR-SEC-001, SSR-SEC-002 |
| Set `OS_CORE_CLOCK_HZ` (400 MHz by default) to the clock of the core | AoU-12 |
| Include the 573,440 accesses of the memory test (16,384 words with 35 accesses each) in the start-up time of the ECU | SSR-OS-004, AoU-10 |

The assumptions of use are in section 7 of the [hazard analysis](HARA_ASS_SEooC_001.md).

(c) 2026 norxs Technology LLC
