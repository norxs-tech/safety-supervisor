# Software Safety Requirements & Traceability Matrix

**Document:** ASS-SEooC-SRS-001, version 0.11.2, 2026-12-24 \
**Scope:** software safety requirements (ISO 26262-6:2018, clause 6) and their verification (clauses 9
to 11) for the Cortex-M7 \
**Source:** safety goals of the [hazard analysis](HARA_ASS_SEooC_001.md)

Legend: Verification: **UT** unit test (ctest case, ASan+UBSan), **SA** static
analysis (cppcheck CI gate), **BLD** build-time gate (`-Werror` / linker /
stack-usage CI), **REV** design review artifact. CI job names refer to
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
| SSR-E2E-007 | Detect repetition and loss, and re-synchronise with the next frame whose CRC is correct | D | `E2E_StatusFromDelta` | UT `e2e_profile5_test`, `e2e_profile22_test` | unit-tests |

## 2. Inter-Core IPC (CDD/IPC_RingBuffer)

| Req ID | Requirement | ASIL | Implementation | Verification | CI Job |
|---|---|---|---|---|---|
| SSR-IPC-001 | Deliver frames producer→consumer unmodified, accepted only after an E2E Profile 5 check over every field of the frame | D | `IPC_RingBuffer_Write/Read` + `ProtectFrame` | UT `ipc_ringbuffer_test` (round-trip, payload compare, corrupted payload) | unit-tests |
| SSR-IPC-002 | Return `IPC_E_EMPTY` on empty ring and `IPC_E_FULL` at capacity; never overwrite unread frames | D | free-running index full/empty checks | UT `ipc_ringbuffer_test` (boundary cases) | unit-tests |
| SSR-IPC-003 | Reject invalid channel IDs and NULL frame pointers | D | parameter guards | UT `ipc_ringbuffer_test` | unit-tests |
| SSR-IPC-004 | Place IPC buffers in non-cacheable Shared SRAM visible to both cores; maintain cache coherency by explicit clean/invalidate | D | `SHARED_SRAM_ATTR` placement; `SCB_*DCache_by_Addr` (startup); MPU region 3 non-cacheable | BLD (map file: 3328B in SHARED_SRAM) + REV | build-m7 |
| SSR-IPC-005 | Discard E2E-failed frames without blocking the channel and report `DEM_EVENT_IPC_E2E_ERROR` | D | `IPC_RingBuffer_Read`, `Os_IpcHandler10ms` | UT `ipc_ringbuffer_test`; REV (handler) | unit-tests |
| SSR-IPC-006 | Report repeated frames and gaps, and reject frames of the other channel (Data ID per channel) | D | `IPC_CheckFrame` | UT `ipc_ringbuffer_test` | unit-tests |

## 3. Watchdog Supervision (BSW/WdgM)

| Req ID | Requirement | ASIL | Implementation | Verification | CI Job |
|---|---|---|---|---|---|
| SSR-WDG-001 | Detect missing alive indications of any supervised entity within one 10 ms window and set local + global status FAILED | D | `WdgM_MainFunction` alive evaluation | UT `wdgm_supervision_test` (starvation case) | unit-tests |
| SSR-WDG-002 | Detect entry→exit deadline overrun (> 8 ms) on the OS tick and set local status EXPIRED until the next initialisation | D | `WdgM_CheckpointReached` deadline check | UT `wdgm_supervision_test` (deadline case) | unit-tests |
| SSR-WDG-003 | Service the hardware SWT only while global status is OK, so a FAILED supervision state leads to hardware reset into safe state | D | SWT service gating in `WdgM_MainFunction` | UT (shadow registers) + REV | unit-tests |
| SSR-WDG-004 | Reject checkpoint reports from unknown supervised entities | D | SEID lookup guard | UT `wdgm_supervision_test` | unit-tests |

## 4. Diagnostics (BSW/DEM)

| Req ID | Requirement | ASIL | Implementation | Verification | CI Job |
|---|---|---|---|---|---|
| SSR-DEM-001 | Confirm a DTC only after the configured debounce threshold of PREFAILED reports | B | counter-based debouncing in `Dem_SetEventStatus` | UT `dem_diagnostics_test` | unit-tests |
| SSR-DEM-002 | Maintain the UDS status bits of ISO 14229-1, annex D (testFailed, pendingDTC, confirmedDTC) and expose them for service $19 | B | `Dem_GetEventUdsStatus` | UT `dem_diagnostics_test` | unit-tests |
| SSR-DEM-003 | Reject unknown event IDs and undefined status values without mutating event state | B | validation-before-mutation in `Dem_SetEventStatus` | UT `dem_diagnostics_test` (regression for 0.9.1 fix) | unit-tests |

## 5. OS Layer: Startup, Scheduling, FFI (os/)

| Req ID | Requirement | ASIL | Implementation | Verification | CI Job |
|---|---|---|---|---|---|
| SSR-OS-001 | Establish a valid C runtime before main(): enable FPU (hard-float ABI prerequisite), copy .data, zero .bss including all MPU-isolated NOLOAD SWC sections | D | `Reset_Handler` | BLD (link, entry symbol) + SBST FPU/vector checks | build-m7 |
| SSR-OS-002 | Execute the 10 ms safety chain (IPC→VD→SA→SSM) run-to-completion in fixed order; worst-case fault reaction ≤ FTTI 20 ms | D | `Os_Task10ms`, non-preemptive cyclic scheduler | REV (FTTI argument in file header) + SSR-WDG-002 runtime monitor | build-m7 |
| SSR-OS-003 | Enforce spatial FFI: no write to code memory, no execution from RAM, faults on access outside the defined map | D | `Mpu_Init` (PRIVDEFENA=0, 6 PMSAv7 regions); MemManage→safe state | REV + BLD (region map mirrors .ld) | build-m7, misra-lint |
| SSR-OS-004 | Verify RAM integrity at startup with a March test (DC ≈ 90% stuck-at per ISO 26262-5 Table D.1); a failed test shall prevent scheduler start | D | `Sbst_RamMarchC`, `Sbst_Run` gate in `Os_InitRuntime` | UT `sbst_ram_march_test` | unit-tests |
| SSR-OS-005 | Verify vector table integrity and FPU enablement at startup | D | `Sbst_Run` (target checks) | REV + BLD | build-m7 |
| SSR-OS-006 | Detect missed task activations (overrun) and report `DEM_EVENT_OS_TASK_OVERRUN`; re-synchronize the schedule without activation bursts | D | `Os_AdvanceRelease` release-counter scheduler | REV (wrap-safe signed compare) | build-m7 |
| SSR-OS-007 | Route all core faults (HardFault/MemManage/BusFault/UsageFault/stack-canary) to the hardware safe state via watchdog expiry | D | fault handlers + `__stack_chk_fail` override | REV | build-m7 |
| SSR-OS-008 | Prohibit dynamic memory allocation; all stack frames statically bounded | D | zero-heap linker config; `-fstack-usage` | BLD (compliance-scan malloc gate; stack-analysis unbounded gate) | compliance-scan, stack-analysis |

## 6. Safety Software Components (SWC)

| Req ID | Requirement | ASIL | Implementation | Verification | CI Job |
|---|---|---|---|---|---|
| SSR-SWC-001 | Never pass on a steering angle above the limit of speed and friction, also not at high speed; enter the safe state at the second violation in a row, hold the last permitted angle and return it to zero without a step | D | `SwcSafetyArbitrator.c` steps 4 and 5 | UT `safety_arbitrator_test` | unit-tests |
| SSR-SWC-002 | Reject AI commands, speed and friction values that are NaN or infinite | D | `SA_IsFiniteF32`, `VD_SetRawSensors` | UT `safety_arbitrator_test`, `vehicle_dynamics_test` | unit-tests |
| SSR-SWC-003 | Reject yaw rate and acceleration outside their bounds in the same cycle | D | `SwcSafetyArbitrator.c` steps 3 and 4 | UT `safety_arbitrator_test` | unit-tests |
| SSR-SWC-004 | Brake and return the steering to zero in the safe state, and keep it until it is released | D | `SwcSafeStateMgr.c` | UT `safety_arbitrator_test` | unit-tests |
| SSR-SWC-005 | Release no AI command without valid sensor data; keep a sensor fault as long as it lasts | D | `SwcVehicleDynamics.c` | UT `vehicle_dynamics_test` | unit-tests |

| SSR-SWC-006 | Accept an estimate of the available road friction only as a finite value above 0 and up to 1.0, and use it for 100 ms; without it use the friction in use, not below 0.10 | D | `VD_SetRoadFriction`, `SA_MaxLateralAccel_mps2` | UT `safety_arbitrator_test`, `vehicle_dynamics_test` | unit-tests |

## 7. Data Integrity Mechanisms (Platform)

| Req ID | Requirement | ASIL | Implementation | Verification | CI Job |
|---|---|---|---|---|---|
| SSR-PLT-001 | Detect single-bit upsets in safety-critical state variables via bitwise-inverse redundant storage | D | `ASIL_D_REDUNDANT_VAR/SET/CHECK` macros | UT `asil_d_redundancy_test` (upsets in either copy) | unit-tests |

## 8. Security & OTA (BSW/Csm, OtaRollback, app_idps)

| Req ID | Requirement | ASIL | Implementation | Verification | CI Job |
|---|---|---|---|---|---|
| SSR-SEC-001 | Authenticate chassis-bound frames with CMAC-AES-128 via the HSE; report MAC failures to DEM | D | `Csm.c` HSE MU descriptors | SA + REV; HIL with the HSE by the integrator | misra-lint |
| SSR-SEC-002 | Start a new firmware only when the port reports a valid signature; commit it after 25 boots; return to the previous bank after a watchdog reset (UN R156) | B | `OtaRollback.c`; signature check in the integrator's port | UT `ota_rollback_test`; HIL for the port by the integrator | unit-tests |
| SSR-SEC-003 | Forward an AI command only with a valid MAC; drop unknown services, wrong lengths and datagrams above the rate limit; use the entry of a silent sender again; keep the limit when the clock fails (UN R155) | D | `app_idps.c` | UT `idps_firewall_test` | unit-tests |

## Coverage of the modules with unit tests

| Metric | Value | Gate |
|---|---|---|
| Line coverage (all modules with unit tests) | 99.0 % | ≥ 90 % (`unit-tests` job, gcovr) |
| Function coverage | 100 % | reported |
| Branch coverage | 94.8 % | reported |
| MC/DC, decisions with several conditions | 87 of 87 conditions | 100 % (`mcdc` job, `tools/check_mcdc.py`) |
| Decisions with one condition, true and false | 152 of 169 | the others are listed in [COVERAGE_DEVIATIONS.md](COVERAGE_DEVIATIONS.md) |

## Open Items

| Item | Who |
|---|---|
| SSR-SEC-001 and the OTA port need tests on hardware with the HSE firmware | Integrator |
| `OS_CORE_CLOCK_HZ` (400 MHz by default) must match the clock tree of the device | Integrator |
| `__stack_chk_guard` is to be set from the random number generator of the HSE | Integrator |
| Supervision of the program flow in `WdgM` | Not implemented |
| 17 decisions with one condition, for example the RAM test with a defect, need fault injection on the target or another calibration | Integrator |

The assumptions of use are in section 7 of the [hazard analysis](HARA_ASS_SEooC_001.md).

(c) 2026 norxs Technology LLC
