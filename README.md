# Autonomous Safety Supervisor

Supervisor between computed driving commands and the actuators of the chassis. It keeps every
command inside an envelope that follows from speed and friction.
A reference implementation by [norxs Technology LLC](https://www.norxs.com/).

[![CI](https://github.com/norxs-tech/safety-supervisor/actions/workflows/ci.yml/badge.svg)](https://github.com/norxs-tech/safety-supervisor/actions/workflows/ci.yml)
[![CodeQL](https://github.com/norxs-tech/safety-supervisor/actions/workflows/codeql.yml/badge.svg)](https://github.com/norxs-tech/safety-supervisor/actions/workflows/codeql.yml)

| | |
|---|---|
| **Version** | 0.11.2 · [Releases](https://github.com/norxs-tech/safety-supervisor/releases) · [Changes](CHANGELOG.md) |
| **Language** | C11, MISRA C:2023 as coding guideline |
| **Target** | NXP S32G: Cortex-M7; firewall library for the Cortex-A53 with QNX |
| **Designed for** | ISO 26262 (ASIL D, SEooC), AUTOSAR R25-11 Classic Platform, UN R155 |
| **Compliance** | [ISO/IEC 5230, ISO/IEC 18974 and NIST CSF 2.0](docs/COMPLIANCE.md) |
| **Part of** | [Zonal E/E reference stack](https://www.norxs.com/capability/zonal#safety-supervisor), www.norxs.com |
| **Bill of materials** | [SPDX 2.3](sbom/safety-supervisor-0.11.2.spdx.json) |
| **License** | [norxs Reference Implementation License v1.0](LICENSE) |

## Overview

The supervisor runs on the Cortex-M7 of an NXP S32G and has the last word on every driving
command of an automated vehicle. Every 10 ms it calculates the steering angle, yaw rate and
acceleration that speed and road friction permit. A request outside this envelope is limited in
the same cycle, and the vehicle is brought to a safe state.

It is written in the style of the AUTOSAR Classic Platform R25-11 and developed as a safety
element out of context (SEooC). What an integrator has to add for use in a product is
listed under [Status and limitations](#status-and-limitations).

![Structure of the supervisor: firewall library, ring buffer, safety chain and basic software](docs/img/structure.svg)

The Cortex-A53 side of the same architecture is in
[vehicle-soa-gateway](https://github.com/norxs-tech/vehicle-soa-gateway).

## Safety envelope

```
a_max = μ · g · 0.70               permitted lateral acceleration, margin 30 %
δ_max = arctan(a_max · L / v²)     permitted steering angle
ψ̇_max = a_max / v                  permitted yaw rate
```

![Permitted steering angle over the speed for three values of the road friction](docs/img/envelope.svg)

- **Friction.** The integrator supplies an estimate of the available friction with
  `VD_SetRoadFriction()`. It counts for 100 ms. Without it, the friction in use counts, which is
  a lower bound: `√(a_x² + a_y²) / g`, filtered. The envelope never assumes less than 0.10.
- **First violation.** The steering angle is limited to the envelope in the same cycle.
- **Second violation in a row,** a yaw rate or acceleration outside its bounds, or a value that
  is not a finite number: safe state in the same cycle. The last permitted angle is held and
  returned to zero over 500 ms with a cubic curve (`3t² - 2t³`), and the vehicle brakes.
- **State variables.** The safe-state flag is stored with its bitwise inverse. A single flipped
  bit is noticed in the next cycle and leads to the safe state.

![A steering request jumps to 12 degrees; the output is limited to 4 degrees and returned to zero](docs/img/response.svg)

Both figures are drawn from the output of the components. The test `readme_figures` repeats the
runs and compares them with the figures, on every push in CI as well.

## Verification

| Check | Result |
|---|---|
| Unit tests on the host (ASan and UBSan) | **13 of 13 groups passed** |
| Line / function coverage of the tested modules | **99.0 % / 100 %** (gcovr), limit in CI 90 % of the lines |
| MC/DC of the tested modules | **87 of 87** conditions in decisions with several conditions; of the decisions with one condition, 152 of 169 have been true and false. The [coverage record](docs/COVERAGE_DEVIATIONS.md) gives the reason for the others |
| E2E Profile 5 and Profile 22 | example vectors of AUTOSAR PRS_E2EProtocol, every single-bit error of a frame |
| cppcheck (`--enable=all`), CodeQL | 0 findings; deviations are recorded in `tools/cppcheck_suppressions.txt` |
| Cortex-M7 image | compiled with `-Werror` and linked in CI |
| Stack | no frame of unknown size, no heap |

<details>
<summary>Test groups</summary>

| ctest case | Module under test | What it verifies |
|---|---|---|
| `crc16_ccitt_kat_test` | `bsw/e2e` | CRC-16/CCITT-FALSE known-answer vector `"123456789" → 0x29B1`; null/zero-length handling |
| `e2e_profile5_test` | `bsw/e2e` | AUTOSAR example vectors; every single-bit error; Data ID; counter wrap, repetition, loss and re-synchronisation; bounds |
| `e2e_profile22_test` | `bsw/e2e` | AUTOSAR example vectors for eight counters; every single-bit error; counter wrap, repetition and loss; bounds |
| `e2e_null_rejection_test` | `bsw/e2e` | Defensive rejection of NULL Config/State/Status (CERT EXP34-C regression test) |
| `ipc_ringbuffer_test` | `cdd/ipc_ringbuffer` | Producer→consumer round-trip; a corrupted payload is rejected without blocking the channel; replay and wrong channel; empty/full boundaries; parameter validation |
| `asil_d_redundancy_test` | `Platform_Types.h` | Bitwise-inverse redundant storage detects single-bit upsets in either copy |
| `wdgm_supervision_test` | `bsw/wdgm` | Alive supervision OK under nominal feed; FAILED on checkpoint starvation; deadline EXPIRED on 9 ms, limit 8 ms, which stays until the reset; SWT serviced via shadow registers |
| `dem_diagnostics_test` | `bsw/dem` | 2-cycle debounce confirmation; ISO 14229-1 UDS status bits (TF/pendingDTC/confirmedDTC); invalid status & unknown event rejection |
| `sbst_ram_march_test` | `os/Sbst.c` | RAM March C- passes on healthy RAM and leaves region zeroed; NULL/zero-length rejection; host-mode `Sbst_Run` |
| `safety_arbitrator_test` | `swc/swc_safety_arbitrator`, `swc/swc_safe_state_mgr` | Steering limited in the first cycle, safe state in the second; no angle above the friction limit at 30 m/s; yaw limit; return to zero without a step; NaN and infinity rejected; watchdog supervision holds in normal operation and in the safe state |
| `vehicle_dynamics_test` | `swc/swc_vehicle_dynamics` | No release without sensor data; speed and friction in use; range and age of the friction estimate; wheel speed and yaw plausibility over 600 cycles |
| `ota_rollback_test` | `bsw/OtaRollback.c` | Unsigned image refused; commit at the 25th boot; rollback and lock after a watchdog reset; invalid retained memory |
| `idps_firewall_test` | `qnx_a53/app_idps` | Service ID in network byte order; MAC mandatory for AI commands; length check; rate limit, also with a full table and without a clock; diagnostic frame accepted by the safety core |

</details>

Every software safety requirement is linked with its implementation, its test and its CI job in
the [traceability matrix](docs/SRS_TRACEABILITY.md).

## Hazards and measures

The table gives the ASIL to which this element is developed. The full analysis, the safety goals
and the assumptions of use are in the [hazard analysis](docs/HARA_ASS_SEooC_001.md).

| Hazard | ASIL | Safety goal | Time (FTTI) |
|---|---|---|---|
| H-01 Unintended lateral deviation | D | Limit the steering angle to what speed and friction permit | 20 ms |
| H-02 Unintended acceleration or braking failure | D | Reject accelerations outside the physical bounds | 20 ms |
| H-03 Yaw instability, rollover | D | Limit the yaw rate | 20 ms |
| H-04 Safe state entered too late | D | Safe state within two task cycles | 20 ms |
| H-05 Manipulated driving command | D | Reject commands without a valid MAC | 1 ms |
| H-06 Manipulated firmware | B | Check the signature before activation | n/a |

| Measure | Where |
|---|---|
| Alive and deadline supervision, hardware watchdog | `WdgM.c` |
| E2E Profile 5 on the channel between the cores | `E2E.c`, `IPC_RingBuffer.c` |
| Separation of the memory regions by the MPU | `Mpu_S32G_M7.c`, linker script |
| Safe-state flag stored with its bitwise inverse | `ASIL_D_REDUNDANT_VAR` in `Platform_Types.h` |
| Diagnostic events with freeze frames | `Dem.c` |
| Self-test of RAM and vector table at start-up | `Sbst.c` |
| No heap, every stack frame of known size | linker script, CI jobs `compliance-scan` and `stack-analysis` |
| MISRA C:2023 as coding guideline, checked with `-Werror` and cppcheck | CI, `tools/cppcheck_suppressions.txt` |

## Modules

| Module | Purpose | Reference |
|---|---|---|
| `SwcSafetyArbitrator` | Envelope, plausibility, override of the request | ISO 26262-6 |
| `SwcVehicleDynamics` | Plausibility of wheel speeds and yaw rate, friction | ISO 26262-6 |
| `SwcSafeStateMgr` | Return of the steering, deceleration, standstill | ISO 26262-6 |
| `E2E` | Profile 5 and Profile 22 | AUTOSAR PRS_E2EProtocol |
| `IPC_RingBuffer` | Two channels in shared memory, 16 slots each, Profile 5 over the whole frame | AUTOSAR CDD |
| `WdgM` | Alive and deadline supervision, hardware watchdog | AUTOSAR SWS_WatchdogManager |
| `Dem` | 18 diagnostic events, freeze frames, UDS status | ISO 14229-1 |
| `Csm` | CMAC-AES-128, AES-256-CBC and random numbers of the NXP HSE | AUTOSAR SWS_CSM |
| `OtaRollback` | Trial boot, commit after 25 boots, return after a watchdog reset. Signature check and flash access are a port of the integrator | UN R156 |
| `os/` | Start-up, MPU regions, self-test of RAM and vector table, scheduler | ARMv7-M |
| `app_idps` | SOME/IP firewall library for the Cortex-A53: service filter, rate limit, CMAC | UN R155, 7.3.7 |

## Assumptions of use

The full list is in section 7 of the [hazard analysis](docs/HARA_ASS_SEooC_001.md).

1. The 10 ms safety task has the highest priority in the operating system and is not preempted.
2. The shared SRAM region is not cached, neither in the MMU of the A53 nor in the MPU of the M7.
3. The HSE runs firmware 3.0.0 or later and holds the CMAC key in slot `0x00000001`.
4. The timeout of the hardware watchdog is 50 ms or longer.
5. The integrator implements the OTA port, including the signature check with the key in HSE slot `0x00000002`.
6. `VD_SetRawSensors()` is called with valid values before the scheduler starts, then in every cycle.
7. `VD_SetRoadFriction()` is called with an estimate of the available friction at least every 100 ms.
8. The integrator monitors the age of the AI command; the supervisor keeps the last valid one.

## Status and limitations

- The unit tests run on the host. The Cortex-M7 image is cross-compiled and linked in CI.
- Register addresses, the SWT instance and clock rates have to be confirmed against the
  reference manual of the device in use (`S32G_SWT0_BASE_ADDR`, `S32G_SWT_CLOCK_HZ`,
  `OS_CORE_CLOCK_HZ`).
- Sensor drivers, the HSE firmware services, NvM and the OTA port are interfaces for the
  integrator. Without sensor data the supervisor keeps the vehicle in the safe state.
- The frame layout of the IPC ring is that of this repository. The A53 gateway in the
  companion repository has a slot layout of its own; an integration selects one of them.
- The rate limit of the firewall covers 64 pairs of source and service. A pair that has been
  silent for 2 s gives its entry to a new one. While all 64 are active, packets of a new pair are
  dropped. An attacker who sends with 64 pairs can cause this, so the switch has to filter
  sources that do not belong to the vehicle.
- The MAC of an AI command protects its payload, not its freshness. Protection against replay
  on the network needs a freshness value, for example with AUTOSAR SecOC.
- Coverage and MC/DC are measured on the host with tools that are not qualified. A check with
  cppcheck is not a statement of MISRA compliance; a programme needs a qualified checker and a
  full record of deviations. There is no safety case and no certification for this code.

## Build and test

Requirements: CMake 3.26 or later and GCC or Clang for the tests; `arm-none-eabi-gcc` 13 or later
with newlib for the Cortex-M7.

```bash
# Tests on the host
cmake -B build/test -G Ninja -DNORXS_TARGET=TEST -DCMAKE_BUILD_TYPE=Debug
cmake --build build/test
ctest --test-dir build/test --output-on-failure

# Image for the Cortex-M7
cmake -B build/m7 -G Ninja -DNORXS_TARGET=M7 -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_C_COMPILER=arm-none-eabi-gcc -DCMAKE_TRY_COMPILE_TARGET_TYPE=STATIC_LIBRARY \
  -DCMAKE_OBJCOPY=arm-none-eabi-objcopy -DCMAKE_SIZE=arm-none-eabi-size
cmake --build build/m7

# Firewall library for the Cortex-A53, here with QNX SDP 8.0
cmake -B build/a53 -G Ninja -DNORXS_TARGET=A53 -DCMAKE_SYSTEM_NAME=QNX \
  -DCMAKE_C_COMPILER=aarch64-unknown-nto-qnx8.0.0-gcc
cmake --build build/a53
```

CI also measures MC/DC (`python3 tools/check_mcdc.py`, needs GCC 14) and runs cppcheck, the check
of the stack frames, a scan for forbidden constructs and the
comparison of the bill of materials with the source tree.

## Documentation

| Document | Content |
|---|---|
| [Hazard analysis](docs/HARA_ASS_SEooC_001.md) | ISO 26262-3, safety goals, assumptions of use |
| [Safety requirements](docs/SRS_TRACEABILITY.md) | Requirement, implementation, test and CI job |
| [Coverage record](docs/COVERAGE_DEVIATIONS.md) | MC/DC, open decisions and their reasons |
| [Compliance](docs/COMPLIANCE.md) | ISO/IEC 5230, ISO/IEC 18974, NIST CSF 2.0 |
| [Changelog](CHANGELOG.md) | Changes of every version |

## Releases

Every release is built by GitHub Actions from a tagged commit whose checks have passed. It
contains the source archive, the bill of materials, SHA-256 checksums and a signed attestation
of its origin. To check a download:

```bash
sha256sum --check SHA256SUMS
gh attestation verify safety-supervisor-0.11.2.tar.gz --repo norxs-tech/safety-supervisor
```

## Support and security

| Subject | Contact |
|---|---|
| Question, defect, proposal | [Issues](https://github.com/norxs-tech/safety-supervisor/issues) |
| Vulnerability | security@norxs.com, in private. See [SECURITY.md](SECURITY.md) |
| License, integration, work products | contact@norxs.com |

[CONTRIBUTING.md](CONTRIBUTING.md) describes the rules for changes.

## License

[norxs Reference Implementation License v1.0](LICENSE). The source can be read, compiled and
run for evaluation; use in a product requires a [commercial license](https://www.norxs.com/licensing).

norxs supplies the license together with the work that a vehicle programme needs:
ISO 26262 work products (HARA, FMEA, FTA, DFA), ISO/SAE 21434 and UN R155 work products, ASPICE
process documentation, integration and maintenance.

(c) 2026 norxs Technology LLC
