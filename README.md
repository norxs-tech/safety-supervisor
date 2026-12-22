# Autonomous Safety Supervisor

Supervisor between computed driving commands and the actuators of the chassis. It keeps every
command inside an envelope that follows from speed and friction.
A reference implementation by [norxs Technology LLC](https://www.norxs.com/).

[![CI](https://github.com/norxs-tech/safety-supervisor/actions/workflows/ci.yml/badge.svg)](https://github.com/norxs-tech/safety-supervisor/actions/workflows/ci.yml)
[![CodeQL](https://github.com/norxs-tech/safety-supervisor/actions/workflows/codeql.yml/badge.svg)](https://github.com/norxs-tech/safety-supervisor/actions/workflows/codeql.yml)

| | |
|---|---|
| **Version** | 0.10.0 · [Releases](https://github.com/norxs-tech/safety-supervisor/releases) · [Changes](CHANGELOG.md) |
| **Language** | C11, MISRA C:2023 as coding guideline |
| **Target** | NXP S32G: Cortex-M7; firewall library for the Cortex-A53 with QNX |
| **Designed for** | ISO 26262 (ASIL D, SEooC), AUTOSAR R25-11 Classic Platform, UN R155 |
| **Compliance** | [ISO/IEC 5230, ISO/IEC 18974 and NIST CSF 2.0](docs/COMPLIANCE.md) |
| **Bill of materials** | [SPDX 2.3](sbom/safety-supervisor-0.10.0.spdx.json) |
| **License** | [norxs Reference Implementation License v1.0](LICENSE) |

---

## What This Is

A reference implementation of an Autonomous Safety-Supervisor Gateway in the style of the
**AUTOSAR R25-11 Classic Platform**, developed as a Safety Element out of Context (SEooC)
for the Cortex-M7 cluster of the NXP S32G. It sits between AI-computed driving commands
and the chassis actuators: a command outside the envelope that follows from speed and
friction is limited, and the vehicle is brought to a safe state.

It shows how we build this kind of software. It is not a production release; what an
integrator has to add is listed under [Status and Limitations](#status-and-limitations).

> **Companion repository:** [norxs SOA Gateway](https://github.com/norxs-tech/autosar-soa-gateway)
> — the Cortex-A53 / QNX SOME/IP & DDS middleware that feeds this supervisor.

---

## System Architecture

```
┌──────────────────────────────────────────────────────────────────┐
│  NXP S32G SoC                                                    │
│                                                                  │
│  ┌───────────────────────────┐   ┌──────────────────────────┐   │
│  │  Cortex-A53  (QNX 8.0)   │   │  Cortex-M7 (AUTOSAR R25) │   │
│  │                           │   │                          │   │
│  │  ┌─────────────────────┐  │   │  ┌────────────────────┐  │   │
│  │  │  SOA Gateway        │  │   │  │SwcSafetyArbitrator │  │   │
│  │  │  (SOME/IP · DDS)    │  │   │  │ μ-Adaptive Envelope│  │   │
│  │  │  [separate repo]    │  │   │  │ ASIL-D Redundancy  │  │   │
│  │  └──────────┬──────────┘  │   │  └────────┬───────────┘  │   │
│  │             │             │   │           │               │   │
│  │  ┌──────────▼──────────┐  │   │  ┌────────▼───────────┐  │   │
│  │  │  app_idps           │  │   │  │SwcVehicleDynamics  │  │   │
│  │  │  (Token Bucket IDPS │  │   │  │ Friction in use    │  │   │
│  │  │   UN R155 Firewall) │  │   │  │ Yaw plausibility   │  │   │
│  │  └──────────┬──────────┘  │   │  └────────┬───────────┘  │   │
│  │             │             │   │           │               │   │
│  │  ┌──────────▼──────────┐  │   │  ┌────────▼───────────┐  │   │
│  │  │  HSE Crypto Engine  │  │   │  │  SwcSafeStateMgr   │  │   │
│  │  │  CMAC-AES-128       │◄─┼───┼─►│  Smooth-Step FSM   │  │   │
│  │  │  Key slots          │  │   │  │  Decel Ramp        │  │   │
│  │  └──────────┬──────────┘  │   │  └────────────────────┘  │   │
│  │             │             │   │                          │   │
│  │  ┌──────────▼──────────┐  │   │  BSW Layer:              │   │
│  │  │  IPC Ring Buffer    │◄─┼───┼─►E2E · WdgM · DEM · CSM │   │
│  │  │  Lock-Free SRAM CDD │  │   │  OtaRollback · MemMap   │   │
│  │  └─────────────────────┘  │   │                          │   │
│  └───────────────────────────┘   └──────────────────────────┘   │
└──────────────────────────────────────────────────────────────────┘
```

---

## Module Inventory

### BSW — Basic Software (AUTOSAR R25-11)

| Module | Files | Purpose | Standard |
|--------|-------|---------|----------|
| **E2E** | `E2E.h/c` | Profile 5 (CRC-16, 8-bit counter, 16-bit Data ID) and Profile 22 (CRC-8H2F, 4-bit counter, Data ID list), verified with the example vectors of the specification | AUTOSAR PRS_E2EProtocol |
| **WdgM** | `WdgM.h/c` | Alive and deadline supervision, hardware SWT service (5ms) | AUTOSAR SWS_WatchdogManager |
| **DEM** | `Dem.h/c` | 18-event DTC catalogue (0xC101–0xC602), freeze frame, UDS status | ISO 14229-1, AUTOSAR SWS_DEM |
| **CSM** | `Csm.h/c` | HSE message-unit interface: CMAC-AES-128, AES-256-CBC, random numbers | AUTOSAR SWS_CSM, FIPS 197 |
| **OtaRollback** | `OtaRollback.c`, `OtaRollback_Port.c` | Bank decision with trial boot, commit after 25 boots and rollback after a watchdog reset. Signature check and flash access are a port that the integrator implements; the port in this repository accepts no new image | UN R156 |
| **MemMap** | `MemMap.h` | AUTOSAR section pragmas: SAFETY_RAM, SHARED_SRAM, CALIB_DATA | AUTOSAR MemMap |

### CDD — Complex Device Driver

| Module | Files | Purpose | Standard |
|--------|-------|---------|----------|
| **IPC_RingBuffer** | `IPC_RingBuffer.h/c` | 2-channel SPSC lock-free ring (16 slots, 64B cache-line isolated), LDREX/STREX atomic, Profile 5 over the whole frame | AUTOSAR SWS_CDD |

### RTE — Runtime Environment

| Module | Files | Purpose |
|--------|-------|---------|
| **Rte_SafetyArbitrator** | `Rte_SafetyArbitrator.h` | IRV types: SafeStateActive, MaxSteerAngle, MaxYawRate, MuRoad, VehicleSpeed |
| **Rte Stubs** | `Rte_SafetyArbitrator_Stubs.c` | VFB `Rte_Read_*` / `Rte_Write_*` implementations |

### SWC — Software Components (ASIL-D)

| Module | Files | Purpose | Standard |
|--------|-------|---------|----------|
| **SwcSafetyArbitrator** | `SwcSafetyArbitrator.c` | μ-adaptive steer/yaw envelope, ASIL-D redundancy check, AI override | ISO 26262 Part 6 |
| **SwcVehicleDynamics** | `SwcVehicleDynamics.h/c` | Wheel speed δ check, yaw plausibility from wheel speeds, friction utilisation | ISO 26262 Part 6 |
| **SwcSafeStateMgr** | `SwcSafeStateMgr.c` | Cubic Hermite smooth-step steer return + deceleration ramp FSM | ISO 26262 Part 6 |

### QNX A53

| Module | Files | Purpose | Standard |
|--------|-------|---------|----------|
| **app_idps** | `app_idps.c` | Token Bucket rate limiter, SOME/IP whitelist firewall, MAC auth | UN R155, 7.3.7 |

---

## Key Safety Algorithms

### 1. μ-Adaptive Safety Envelope (`SwcSafetyArbitrator.c`)

Physics-based steer and yaw rate limiting derived from real-time road friction:

```
Ay_max    = μ_road × g × 0.70           (30% safety margin on Kamm circle)
steer_max = arctan(Ay_max × L / v²)     (Ackermann geometry, deg)
ψ̇_max    = Ay_max / v                   (yaw rate limit, rad/s)
```

A steering request outside this envelope is limited to it in the same 10ms cycle; the second
violation in a row enters the safe state. A yaw rate or acceleration outside its bounds, and
any value that is not a finite number, enters the safe state in the same cycle.

### 2. Friction Utilisation (`SwcVehicleDynamics.c`)

```
μ_used  = √(Ay² + Ax²) / g               (friction the vehicle uses)
μ_filt  = 0.05 × μ_used + 0.95 × μ_filt  (1st-order LP filter, α = 0.05)
```

The friction in use is a lower bound of the friction the road offers. It keeps the envelope
on the safe side, but on a straight road at constant speed the envelope becomes tight. A
production system supplies its own friction estimate (AoU-08).

### 3. Smooth-Step Steer Return (`SwcSafeStateMgr.c`)

Jerk-free steering return on safe state entry using Cubic Hermite interpolation:

```
t_norm     = elapsed_cycles / total_cycles
smoothstep = 3t² - 2t³
steer(t)   = steer_start × (1 − smoothstep)   → 0° at t = 1
```

### 4. ASIL-D Bitwise Redundancy (`Platform_Types.h` — ISO 26262-6 Table 9)

All safety-critical boolean state variables stored as (x, ~x) pairs:

```c
ASIL_D_SET(SA_SafeStateActive, 1UL);    /* writes value AND bitwise inverse */
ASIL_D_CHECK(SA_SafeStateActive);       /* TRUE if (x ^ ~x) == 0xFFFFFFFF  */
```

Single-bit upset detected within one task cycle → immediate safe state entry.

---

## ISO 26262 Measures

| Measure | Where | Reference |
|---------|--------|-----------|
| No heap (linker `HEAP_SIZE = 0`) | `tools/s32g_m7_safety.ld`, CI scan | §7.4.11 |
| MISRA C:2023 as coding guideline, checked with compiler warnings (`-Werror`) and cppcheck | CI, `tools/cppcheck_suppressions.txt` | §7.4.11 |
| Stack usage reports (`.su` files, CI gate) | CI `stack-analysis` | §7.4.10 |
| Watchdog alive and deadline supervision | `WdgM.c` | §7.4.7 |
| E2E Profile 5 on the IPC channel | `E2E.c`, `IPC_RingBuffer.c` | §7.5.4 |
| DEM event logging with freeze frames | `Dem.c` | §7.4.8 |
| Spatial isolation (MPU) | `Mpu_S32G_M7.c`, linker script | §7.4.3 |
| Hardware watchdog (SWT) | `WdgM_MainFunction` | §7.4.7 |
| Bitwise redundancy of the safe-state flag | `ASIL_D_REDUNDANT_VAR` macro | Table 9 |
| Fault reaction within 20ms | 10ms task, 2-cycle debounce | §7.4.6 |

A check with cppcheck is not a MISRA compliance statement; a programme needs a qualified
checker and a full deviation record.

---

## Hazard Analysis (HARA — ISO 26262-3)

See [`docs/HARA_ASS_SEooC_001.md`](docs/HARA_ASS_SEooC_001.md) for the complete
Hazard Analysis and Risk Assessment. The table gives the ASIL that this SEooC is developed
to, which is at least the ASIL that follows from the assessment.

| Hazard | ASIL | Safety Goal | FTTI |
|--------|------|-------------|------|
| H-01: Unintended lateral deviation | ASIL-D | Limit steer to μ-envelope | 20ms |
| H-02: Unintended acceleration / brake failure | ASIL-D | Limit accel/decel | 20ms |
| H-03: Yaw instability (rollover) | ASIL-D | Limit yaw rate | 20ms |
| H-04: Delayed safe state entry | ASIL-D | Safe state < 20ms | 20ms |
| H-05: Corrupted AI command injection | ASIL-D | Reject unauth cmds | 1ms |
| H-06: Malicious OTA firmware | ASIL-B | Secure OTA verify | N/A |

---

## Assumptions of Use (AoU)

Key integration responsibilities (full list in `docs/HARA_ASS_SEooC_001.md` §7):

1. M7 10ms safety task must be the highest OS priority (no preemption)
2. Shared SRAM region must be non-cached in both A53 MMU and M7 MPU tables
3. HSE firmware ≥ v3.0.0 must be provisioned with CMAC key in slot `0x00000001`
4. Hardware SWT timeout configured ≥ 50ms
5. The integrator implements the OTA port, including the signature check with the key in HSE slot `0x00000002`
6. `VD_SetRawSensors()` is called with valid values before the scheduler starts, then in every cycle
7. The integrator monitors the age of the AI command; the supervisor keeps the last valid one

---

## Status and Limitations

- The unit tests run on the host. The Cortex-M7 image is cross-compiled and linked in CI.
- Register addresses, the SWT instance and clock rates have to be confirmed against the
  reference manual of the device in use (`S32G_SWT0_BASE_ADDR`, `S32G_SWT_CLOCK_HZ`,
  `OS_CORE_CLOCK_HZ`).
- Sensor drivers, the HSE firmware services, NvM and the OTA port are interfaces for the
  integrator. Without sensor data the supervisor keeps the vehicle in the safe state.
- The frame layout of the IPC ring is that of this repository. The A53 gateway in the
  companion repository has a slot layout of its own; an integration selects one of them.
- The MAC of an AI command protects its payload, not its freshness. Protection against replay
  on the network needs a freshness value, for example with AUTOSAR SecOC.

---

## Build Instructions

### Prerequisites
- `arm-none-eabi-gcc` ≥ 13.0 (ARM Embedded Toolchain)
- `cmake` ≥ 3.26
- `libm` (statically linked for `sqrtf`, `atanf`)
- QNX SDP 8.0, or any AArch64 POSIX toolchain (for the A53 firewall library only)
- `cppcheck` (for static analysis)

### M7 Safety Core (production)
```bash
cmake -B build/m7 -DNORXS_TARGET=M7 \
  -DCMAKE_C_COMPILER=arm-none-eabi-gcc \
  -DCMAKE_TRY_COMPILE_TARGET_TYPE=STATIC_LIBRARY \
  -DCMAKE_OBJCOPY=arm-none-eabi-objcopy \
  -DCMAKE_SIZE=arm-none-eabi-size \
  -DCMAKE_BUILD_TYPE=Release
cmake --build build/m7 -j$(nproc)
# Outputs: build/m7/m7_safety_supervisor.elf / .hex / .bin / .map
```

### A53 Firewall Library (QNX)
```bash
source /path/to/qnx800/qnxsdp-env.sh
cmake -B build/a53 -DNORXS_TARGET=A53 \
  -DCMAKE_C_COMPILER=aarch64-unknown-nto-qnx8.0.0-gcc \
  -DCMAKE_SYSTEM_NAME=QNX
cmake --build build/a53 -j$(nproc)
# Output: liba53_idps.a, to be linked with the A53 ports of the IPC driver and the HSE service
```

### Host-Native Unit Tests (CI / development)
```bash
cmake -B build/test -DNORXS_TARGET=TEST -DCMAKE_BUILD_TYPE=Debug
cmake --build build/test -j$(nproc)
ctest --test-dir build/test -V --output-junit unit-test-report.xml
```

All tests run under **AddressSanitizer + UndefinedBehaviorSanitizer**. The CI
`unit-tests` job uploads the JUnit XML report and full ctest logs as the
`unit-test-results` artifact on every run.

| ctest case | Module under test | What it verifies |
|---|---|---|
| `crc16_ccitt_kat_test` | `bsw/e2e` | CRC-16/CCITT-FALSE known-answer vector `"123456789" → 0x29B1`; null/zero-length handling |
| `e2e_profile5_test` | `bsw/e2e` | AUTOSAR example vectors; every single-bit error; Data ID; counter wrap, repetition, loss and re-synchronisation; bounds |
| `e2e_profile22_test` | `bsw/e2e` | AUTOSAR example vectors for eight counters; every single-bit error; counter wrap, repetition and loss; bounds |
| `e2e_null_rejection_test` | `bsw/e2e` | Defensive rejection of NULL Config/State/Status (CERT EXP34-C regression test) |
| `ipc_ringbuffer_test` | `cdd/ipc_ringbuffer` | Producer→consumer round-trip; a corrupted payload is rejected without blocking the channel; replay and wrong channel; empty/full boundaries; parameter validation |
| `asil_d_redundancy_test` | `Platform_Types.h` | Bitwise-inverse redundant storage detects single-bit upsets in either copy |
| `wdgm_supervision_test` | `bsw/wdgm` | Alive supervision OK under nominal feed; FAILED on checkpoint starvation; deadline EXPIRED on 9ms > 8ms limit, which stays until the reset; SWT serviced via shadow registers |
| `dem_diagnostics_test` | `bsw/dem` | 2-cycle debounce confirmation; ISO 14229-1 UDS status bits (TF/pendingDTC/confirmedDTC); invalid status & unknown event rejection |
| `sbst_ram_march_test` | `os/Sbst.c` | RAM March C- passes on healthy RAM and leaves region zeroed; NULL/zero-length rejection; host-mode `Sbst_Run` |
| `safety_arbitrator_test` | `swc/swc_safety_arbitrator`, `swc/swc_safe_state_mgr` | Steering limited in the first cycle, safe state in the second; NaN and infinity rejected; static bounds; watchdog supervision holds in normal operation and in the safe state |
| `vehicle_dynamics_test` | `swc/swc_vehicle_dynamics` | No release without sensor data; speed and friction utilisation; wheel speed and yaw plausibility over 600 cycles |
| `ota_rollback_test` | `bsw/OtaRollback.c` | Unsigned image refused; commit at the 25th boot; rollback and lock after a watchdog reset; invalid retained memory |
| `idps_firewall_test` | `qnx_a53/app_idps` | Service ID in network byte order; MAC mandatory for AI commands; length check; rate limit; diagnostic frame accepted by the safety core |

The `unit-tests` CI job additionally builds a gcov-instrumented variant and
**gates line coverage at ≥ 90%** over the unit-tested modules (current: 96.1%
line / 98.9% function, gcovr Cobertura XML uploaded as `coverage-report`).
Requirement-level traceability (SSR → module → test → CI job) is maintained in
**[docs/SRS_TRACEABILITY.md](docs/SRS_TRACEABILITY.md)**.


### Stack Usage Analysis
```bash
find build/m7 -name "*.su" | xargs cat | sort -t$'\t' -k2 -rn | head -20
# CI will FAIL if any "?" (unbounded) entry is present
```

### Static Analysis (MISRA C proxy)
```bash
cppcheck --enable=all --error-exitcode=1 \
  --suppressions-list=tools/cppcheck_suppressions.txt --inline-suppr \
  -I include/types -I src/m7_rtos/bsw -I src/m7_rtos/bsw/e2e \
  --std=c11 src/m7_rtos/ src/qnx_a53/
# Zero findings policy: error/warning level findings are never suppressed;
# style-level deviations are documented in tools/cppcheck_suppressions.txt
# (MISRA Compliance:2020 deviation-record format).
```

---

## Repository Structure

```
safety-supervisor/
├── include/types/
│   └── Platform_Types.h          AUTOSAR R25-11 types + ASIL-D macros
├── src/
│   ├── m7_rtos/
│   │   ├── bsw/                  Basic Software (AUTOSAR R25-11)
│   │   │   ├── e2e/              E2E Profile 5 & 22
│   │   │   ├── wdgm/             Watchdog Manager (LET monitoring)
│   │   │   ├── dem/              Diagnostic Event Manager + DTC catalogue
│   │   │   ├── csm/              Crypto Service Manager (NXP HSE MU)
│   │   │   ├── memmap/           AUTOSAR MemMap section pragmas
│   │   │   ├── OtaRollback.c     Bank decision: trial boot, commit, rollback
│   │   │   └── OtaRollback_Port.c  Hardware port, replaced by the integrator
│   │   ├── cdd/                  Complex Device Driver
│   │   │   └── ipc_ringbuffer/   Lock-free cross-core SRAM ring buffer
│   │   ├── os/                   Cortex-M7 startup, FFI, diagnostics, scheduler
│   │   │   ├── startup_s32g_m7.c Vector table, FPU enable, Reset_Handler, fault→safe-state,
│   │   │   │                     stack-canary hooks, release-counter scheduler w/ overrun DEM
│   │   │   ├── Mpu_S32G_M7.c     PMSAv7 MPU: 6-region FFI map, PRIVDEFENA=0
│   │   │   └── Sbst.c            Boot self-test: RAM March C-, vector table, FPU
│   │   ├── rte/                  Runtime Environment (auto-generated)
│   │   │   ├── Rte_SafetyArbitrator.h
│   │   │   └── Rte_SafetyArbitrator_Stubs.c
│   │   └── swc/                  Software Components (ASIL-D)
│   │       ├── swc_safety_arbitrator/   μ-adaptive envelope arbitration
│   │       ├── swc_vehicle_dynamics/    Sensor plausibility + friction utilisation
│   │       └── swc_safe_state_mgr/      Smooth-step FSM
│   └── qnx_a53/
│       └── app_idps/             SOME/IP firewall library (UN R155)
├── tools/
│   ├── s32g_m7_safety.ld         GNU LD linker script (MPU region layout)
│   ├── cppcheck_suppressions.txt Documented static-analysis deviation records
│   └── generate_sbom.py          SPDX 2.3 SBOM generator
├── sbom/
│   └── safety-supervisor-*.spdx.json  Machine-readable SBOM (per-file checksums)
├── docs/
│   ├── HARA_ASS_SEooC_001.md     Hazard Analysis & Risk Assessment
│   ├── SRS_TRACEABILITY.md       Software safety requirements ↔ code ↔ test matrix
│   └── COMPLIANCE.md             OpenChain ISO 5230 / 18974 + NIST CSF 2.0 mapping
├── .github/
│   ├── workflows/ci.yml          7-job CI: tests · M7 build · A53 build · stack · lint · compliance · supply-chain
│   ├── workflows/release.yml     Release with bill of materials and attestation
│   └── PULL_REQUEST_TEMPLATE.md
├── CMakeLists.txt                Multi-target build (M7 / A53 / TEST)
├── LICENSE                       norxs Reference Implementation License v1.0
├── NOTICE                        Third-party & trademark notices (none bundled)
├── SECURITY.md                   Coordinated vulnerability disclosure (ISO/IEC 18974)
├── CHANGELOG.md                  Full version history
├── CONTRIBUTING.md               Coding standards & contribution guide
└── README.md                     This file
```

---

## Related Repository

This project is the **Cortex-M7 safety supervisor** half of the norxs NXP S32G
dual-core safety architecture. The companion repository implements the
**Cortex-A53 SOA Gateway** (SOME/IP & DDS middleware):

**[autosar-soa-gateway](https://github.com/norxs-tech/autosar-soa-gateway)**
— SOME/IP & DDS integration, access control, E2E Profile 5, HSE adapter, rate limiter,
safety arbitrator (A53 side), QNX/POSIX, AUTOSAR C++14

Together the two repositories show a mixed-criticality safety architecture for automated
driving on the NXP S32G.

---

## Security and Compliance

The compliance program is described in [docs/COMPLIANCE.md](docs/COMPLIANCE.md):

- **OpenChain ISO/IEC 5230:2020 (license compliance)** — SPDX 2.3 SBOM with
  per-file SHA-1/SHA-256 checksums under [`sbom/`](sbom/), `NOTICE`, per-file
  copyright headers, and CI-enforced full-repository SBOM coverage. The codebase
  has no third-party runtime dependency.
- **OpenChain ISO/IEC 18974:2023 (security assurance)** — coordinated
  vulnerability disclosure policy with triage SLAs in
  [SECURITY.md](SECURITY.md); static analysis + ASan/UBSan gates on every commit.
- **NIST Cybersecurity Framework 2.0** — Govern/Identify/Protect/Detect/
  Respond/Recover mapping table in [docs/COMPLIANCE.md](docs/COMPLIANCE.md),
  realized in code by E2E-protected IPC, CMAC frame authentication, IDPS
  monitoring, FTTI-bounded safe-state response, and the OTA rollback logic.

The CI job `supply-chain-compliance` fails the build if the SBOM does not
catalogue every repository file, if any source file lacks the norxs copyright
header, or if `SECURITY.md` / `NOTICE` / `LICENSE` are missing.

To regenerate the SBOM after changing files:

```bash
python3 tools/generate_sbom.py 0.10.0
```

---

## Support

| Subject | Way |
|---------|-----|
| Question, defect, proposal | [Issues](https://github.com/norxs-tech/safety-supervisor/issues) |
| Vulnerability | In private to security@norxs.com, see [SECURITY.md](SECURITY.md) |
| License, integration, work products | contact@norxs.com |

[CONTRIBUTING.md](CONTRIBUTING.md) describes the rules for changes.

---

## License and Commercial Use

This reference implementation is published under the
[norxs Reference Implementation License v1.0](LICENSE). Commercial use requires a separate license
agreement, see [licensing](https://www.norxs.com/licensing).

norxs Technology LLC offers:

- Source rights for use in products
- ISO 26262 safety work products (HARA, FMEA, FTA, DFA)
- UN R155 / ISO/SAE 21434 cybersecurity work products
- ASPICE process documentation
- Long-term engineering support and maintenance

**Contact:** [www.norxs.com](https://www.norxs.com/) · contact@norxs.com

---

## Standards

ISO 26262 · AUTOSAR R25-11 · MISRA C:2023 · UN R155 · UN R156 · ISO 14229-1 · ASPICE

---

*(c) 2026 norxs Technology LLC. All rights reserved.*
