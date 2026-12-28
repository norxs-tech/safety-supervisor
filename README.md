# Autonomous Safety Supervisor

Supervisor between computed driving commands and the actuators of the chassis. It keeps every
command inside an envelope of steering angle, yaw rate and acceleration.
A reference implementation by [norxs Technology LLC](https://www.norxs.com/).

[![CI](https://github.com/norxs-tech/safety-supervisor/actions/workflows/ci.yml/badge.svg)](https://github.com/norxs-tech/safety-supervisor/actions/workflows/ci.yml)
[![CodeQL](https://github.com/norxs-tech/safety-supervisor/actions/workflows/codeql.yml/badge.svg)](https://github.com/norxs-tech/safety-supervisor/actions/workflows/codeql.yml)

| | |
|---|---|
| **Version** | 0.12.0 · [Releases](https://github.com/norxs-tech/safety-supervisor/releases) · [Changes](CHANGELOG.md) |
| **Language** | C11, MISRA C:2023 as coding guideline |
| **Target** | NXP S32G: Cortex-M7; firewall library for the Cortex-A53 with QNX |
| **Designed for** | ISO 26262 (ASIL D, SEooC), AUTOSAR R25-11 Classic Platform, UN R155 |
| **Compliance** | [ISO/IEC 5230, ISO/IEC 18974 and NIST CSF 2.0](docs/COMPLIANCE.md) |
| **Part of** | [Zonal E/E reference stack](https://www.norxs.com/capability/zonal#safety-supervisor), www.norxs.com |
| **Bill of materials** | [SPDX 2.3](sbom/safety-supervisor.spdx.json) |
| **License** | [norxs Reference Implementation License v1.0](LICENSE) |

## Overview

The supervisor runs on the Cortex-M7 of an NXP S32G and has the last word on every driving
command of an automated vehicle. Every 10 ms it calculates the steering angle and the yaw rate
that speed and road friction permit, and compares the acceleration with fixed bounds. A steering
request outside this envelope is limited in the same cycle. The second one in a row, or another
value outside its bounds, brings the vehicle to a safe state.

It is developed as a safety element out of context (SEooC) in the style of the AUTOSAR Classic
Platform R25-11. An [ARXML file](autosar/SafetySupervisor.arxml) describes the software
components with their ports, runnables and tasks, and the runtime environment (RTE) is generated
from it. The tasks of the integrator are listed under
[Status and limitations](#status-and-limitations).

![Structure of the supervisor: firewall library, ring buffer, safety chain and basic software](docs/img/structure.svg)

The Cortex-A53 side of the same architecture is in
[vehicle-soa-gateway](https://github.com/norxs-tech/vehicle-soa-gateway).

## Safety envelope

```
a_max = μ · g · 0.70               permitted lateral acceleration, margin 30 %
δ_max = arctan(a_max · L / v²)     permitted steering angle
ψ̇_max = a_max / v                  permitted yaw rate
```

All steering angles are angles of the front wheels. At low speed the limits are those of the
vehicle: a lock angle of 36°, and a yaw rate of 1.5 rad/s, which alone counts below 2 m/s.

![Permitted steering angle over the speed for three values of the road friction](docs/img/envelope.svg)

- **Friction.** The integrator supplies an estimate of the available friction on the port
  `RoadFriction`. It counts for 100 ms. Without it, the friction in use counts, which is a lower
  bound: `√(a_x² + a_y²) / g`, filtered. The envelope never assumes less than 0.10.
- **First violation.** The steering angle is limited to the envelope in the same cycle.
- **Second violation in a row,** a steering angle above the lock angle, a yaw rate or acceleration
  outside its bounds, or a value that is not a finite number: safe state in the same cycle. The
  steering returns from the last permitted angle to zero within 500 ms on a cubic curve
  (`3t² - 2t³`), and the vehicle brakes until it stands still.
- **Loss of commands.** A command is used in the cycle in which it arrives and in the next one. The
  stop begins with the third cycle, 21 to 30 ms after the last command.
- **Flipped bits.** The state of the components, the data of the ports, the time of the scheduler
  and the state of the watchdog manager are stored twice, as value and bitwise inverse. A flipped
  bit is noticed when the value is read, and the next command to the actuators already belongs to
  the safe state. In the scheduler and in the watchdog manager it also leads to a reset by the
  hardware watchdog. An update flag with a flipped bit counts as a value that has not come.
- **Release.** The supervisor starts in the safe state. It leaves the safe state when the integrator
  requests this on the port `ReleaseRequest`, in a cycle in which the command and the state of the
  vehicle are in order.

![A steering request jumps to 12 degrees; the output is limited to 4 degrees and returned to zero](docs/img/response.svg)

Both figures are drawn from the output of the components. The test `readme_figures` repeats the
runs and compares them with the figures, on every push in CI as well.

## Verification

| Check | Result |
|---|---|
| Unit tests (ASan and UBSan) | **18 of 18 groups passed** |
| Line / function / branch coverage of the tested modules | **100 % / 100 % / 99.6 %** (gcovr), limit in CI 99 % of the lines |
| MC/DC of the tested modules | **139 of 139** conditions in decisions with several conditions; of the decisions with one condition, 204 of 207 have been true and false. The [coverage record](docs/COVERAGE_DEVIATIONS.md) gives the reason for the others |
| Strength of the tests | every condition replaced by true and by false, one at a time: the tests notice **715 of 716** replacements. The coverage record gives the reason for the other one |
| Fault injection | every bit of a command packet and of its way through the shared memory, and one bit before every access to a variable of the safety chain that is stored twice (5,040 cases): **no wrong command** at the actuators |
| E2E Profile 5 and Profile 22 | example vectors of AUTOSAR PRS_E2EProtocol, every single-bit error of a frame |
| ARXML file | valid against the AUTOSAR schema of R25-11 (`AUTOSAR_00054.xsd`); CI compares the RTE with the output of the generator |
| cppcheck (`--enable=all`) with its MISRA rules | 0 findings in `src` and `include`, with the data sizes of the target. The [deviations](tools/cppcheck_suppressions.txt) are recorded with their files and reasons |
| CodeQL (`security-and-quality`) | no open finding, checked with every push |
| Cortex-M7 image | compiled with `-Werror` and linked in CI |
| Stack of the Cortex-M7 | at most 956 of 16,384 bytes, nested exceptions included; no recursion, no heap |
| Variables of the Cortex-M7 image | 23 are stored twice; the other 15 are listed with their reason in `tools/check_variables.py` |

<details>
<summary>Test groups</summary>

| ctest case | Module under test | What it verifies |
|---|---|---|
| `crc16_ccitt_kat_test` | `bsw/e2e` | CRC-16/CCITT-FALSE known-answer vector `"123456789" → 0x29B1`; null/zero-length handling |
| `e2e_profile5_test` | `bsw/e2e` | AUTOSAR example vectors; every single-bit error; Data ID; counter wrap, repetition, loss and re-synchronization; bounds |
| `e2e_profile22_test` | `bsw/e2e` | AUTOSAR example vectors for eight counters; every single-bit error; counter wrap, repetition and loss; bounds |
| `e2e_null_rejection_test` | `bsw/e2e` | Defensive rejection of NULL Config/State/Status (CERT EXP34-C) |
| `ipc_ringbuffer_test` | `cdd/ipc_ringbuffer` | Producer→consumer round-trip; a corrupted payload is rejected without blocking the channel; replay and wrong channel; empty/full boundaries; parameter validation; every flipped bit of both indices; no old frame after a new start; order of cache maintenance and indices |
| `safe_data_test` | `bsw/safedata` | Every flipped bit in either copy, for every size; memory that has never been stored is refused |
| `wdgm_supervision_test` | `bsw/wdgm` | Missing and surplus indications; deadlines of the four supervised entities and of the whole chain, exact to the millisecond; every wrong order of two checkpoints; every flipped bit of its state. With a model of the SWT: setting checked and locked, one minute of operation without a reset, reset 50 ms after the last service |
| `dem_diagnostics_test` | `bsw/dem` | All bits of the ISO 14229-1 status byte; reports counted in a row; first freeze frame of a failure kept until the next one, and read again; unknown events and reports refused |
| `sbst_ram_march_test` | `os/Sbst.c`, `os/Sbst_March.h` | In a model of the RAM, the start-up test finds every stuck bit, every bit that changes in one direction only, wrong addresses and the coupling of two bits, in the same word as well; every changed bit of the first two vectors; access to the FPU |
| `rte_ports_test` | `rte` | Initial value, value, update flag and mode of every port; every flipped bit refused; an interrupt before any byte of an access never gives mixed data |
| `vehicle_dynamics_test` | `swc/swc_vehicle_dynamics` | Age, values and ranges of a sensor sample; wheel speeds and yaw rate against each other; friction in use, range and age of the estimate; event for low friction; every flipped bit of the state and the ports |
| `safety_arbitrator_test` | `swc/swc_safety_arbitrator` | Steering limited in the first cycle, safe state in the second; no angle above the friction limit; every bound at its limit; NaN and infinity rejected; age of the inputs; release; every flipped bit of the state and the ports; freeze frame |
| `safe_state_mgr_test` | `swc/swc_safe_state_mgr` | Every cause of the safe state; return of the steering and braking compared with the formulas; standstill; every flipped bit of the state and the ports |
| `scheduler_test` | `os/Os.c` | Start sequence; periods and order of the tasks; lost activations; wrap of the tick; every flipped bit of the time and of the interrupt lock |
| `safety_chain_test` | all of them together | A command on its way from the network through firewall, ring buffer and safety chain to the actuators, at every point in time of a cycle; loss of commands; stop from 30 m/s; the fault injection of the table above |
| `ota_rollback_test` | `bsw/OtaRollback.c` | Trial only after a request; unsigned image refused; commit at the 25th boot; rollback and lock after a watchdog reset, also of an image that fails in its self-test; loss of the retained memory |
| `idps_firewall_test` | `qnx_a53/app_idps` | Service ID in network byte order; MAC mandatory for AI commands; length check; rate limit of each service, also with a full table and without a clock; no packet passes without the lock of the module; report of the fifth dropped packet accepted by the safety core |
| `csm_hse_test` | `bsw/csm` | With a model of the HSE: MAC for every length of the data, every changed bit of MAC and data noticed; answer codes; missing keys; a late answer is never used for the next request; AES-CBC; random numbers |

</details>

Every software safety requirement is linked with its implementation, its test and its CI job in
the [traceability matrix](docs/SRS_TRACEABILITY.md).

### Platforms

The following platforms (OS/CPU combinations) are tested in CI with every change. The tests of a
release run on its source archive, on x86_64 and aarch64. A release lists 21 results: the 18 groups
above, the test of the RTE generator, the comparison of the RTE with its output, and the check of the
figures in this README.

| OS | CPU | Compiler |
|---|---|---|
| Linux | x86_64 | GCC 13 with ASan and UBSan |
| Linux | x86_64 | Clang 18 with ASan and UBSan |
| Linux | aarch64 | GCC 13 with ASan and UBSan, compiled for the Cortex-A53 |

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
| Alive, deadline and logical supervision, hardware watchdog | `WdgM.c` |
| No scheduler without watchdog, MPU and self-test | `Os.c`, `startup_s32g_m7.c` |
| E2E Profile 5 on the channel between the cores | `E2E.c`, `IPC_RingBuffer.c` |
| Separation of the memory regions by the MPU | `Mpu_S32G_M7.c`, linker script |
| Variables stored twice, as value and bitwise inverse | `SafeData.c`, `tools/check_variables.py` |
| Age of every command and every sensor sample | `SwcSafetyArbitrator.c`, `SwcVehicleDynamics.c` |
| Diagnostic events with freeze frames | `Dem.c` |
| Test of the whole DTCM, the vector table and the FPU at start-up | `Sbst_March.h`, `Sbst.c` |
| No heap, no recursion, need of stack calculated from the image | linker script, `tools/check_stack.py` |
| MISRA C:2023 as coding guideline, checked with the rules of cppcheck | `tools/run_cppcheck.sh` |

## Modules

| Module | Purpose | Reference |
|---|---|---|
| `SwcSafetyArbitrator` | Envelope, plausibility, override of the request | ISO 26262-6 |
| `SwcVehicleDynamics` | Plausibility of wheel speeds and yaw rate, friction | ISO 26262-6 |
| `SwcSafeStateMgr` | Only sender of commands to the actuators. Return of the steering, deceleration, standstill | ISO 26262-6 |
| `IpcHandler` | Takes the commands out of the ring buffer | AUTOSAR CDD |
| `VehicleIo` | Sensors and actuators. A port of the integrator | AUTOSAR CDD |
| `Rte` | Ports, modes and tasks. Generated by `tools/generate_rte.py` | AUTOSAR SWS_RTE |
| `SafeData` | Variables that are stored twice | ISO 26262-6 |
| `E2E` | Profile 5 and Profile 22 | AUTOSAR PRS_E2EProtocol |
| `IPC_RingBuffer` | Two channels in shared memory, 16 slots each, Profile 5 over the whole frame | AUTOSAR CDD |
| `WdgM` | Alive, deadline and logical supervision, hardware watchdog | AUTOSAR SWS_WatchdogManager |
| `Dem` | 20 diagnostic events, eight freeze frames, UDS status | ISO 14229-1 |
| `Csm` | CMAC-AES-128, AES-256-CBC and random numbers of the NXP HSE. Key handles and two identifiers of the HSE firmware are a port of the integrator | NIST SP 800-38A, SP 800-38B |
| `OtaRollback` | Trial boot on request, commit after 25 boots, return after a watchdog reset. Signature check and flash access are a port of the integrator | UN R156 |
| `os/` | Start-up, MPU regions, self-test, scheduler | ARMv7-M |
| `app_idps` | SOME/IP firewall library for the Cortex-A53: service filter, rate limit, CMAC | UN R155, 7.3.7 |

## Assumptions of use

The full list is in section 7 of the [hazard analysis](docs/HARA_ASS_SEooC_001.md).

1. The 10 ms safety task has the highest priority in the operating system and is not preempted.
2. The shared SRAM region is not cached, neither in the MMU of the A53 nor in the MPU of the M7.
3. The HSE runs the firmware of NXP, the keys are installed, and the integrator implements
   `Csm_Port.c`. Without it, every service of the `Csm` refuses its requests.
4. The hardware watchdog resets the device 50 ms after its last service. Every actuator takes its
   safe state when commands stay out.
5. The integrator implements the OTA port, including the signature check.
6. The integrator implements `VehicleIo_Port.c`. It supplies the measured values in every cycle and
   sends the chassis command to the actuators.
7. An estimate of the available friction comes at least every 100 ms.
8. The perception computer sends a command every 10 ms.
9. Commands and measured values give the steering angle at the front wheels.
10. The integrator decides when the safe state may end.

## Status and limitations

- CI runs the unit tests on x86_64 and aarch64, and compiles and links the image for the Cortex-M7.
- The integrator sets memory map, register addresses and clocks according to the reference manual of
  the device (`tools/s32g_m7_safety.ld`, `S32G_SWT0_BASE_ADDR`, `S32G_SWT_CLOCK_HZ`,
  `CSM_HSE_MU_BASE_ADDR`, `OS_CORE_CLOCK_HZ`).
- The integrator supplies the drivers for sensors and actuators, the ports of `Csm` and
  `OtaRollback`, and the storage of the diagnostic events. Without sensor data the supervisor keeps
  the vehicle in the safe state.
- The boot firmware loads the image and initializes the memories that have error correction. The
  start-up code does not switch on the caches.
- The start-up self-test of the memory covers the DTCM, which holds the stack and all variables of
  the safety chain: 64 KB, 16,384 words with 35 accesses each, 573,440 accesses in total (15 reads
  and 20 writes per word, checked in `tests/test_sbst.c`). The other memories belong to the boot
  firmware.
- Local variables on the stack are stored once. For them the design relies on the lockstep of the
  cores and on the error correction of the memory.
- The IPC ring has the frame layout of this repository. The A53 gateway in the companion repository
  has a slot layout of its own; the integrator selects one of them for both cores.
- The rate limit of the firewall covers 64 pairs of source and service. A pair that has been silent,
  for 100 ms with commands and for 2 s with the other services, gives its entry to a new one. While
  all 64 are active, packets of a new pair are dropped. An attacker who sends with 64 pairs can cause
  this, so the integrator sets the switch to filter sources that do not belong to the vehicle.
- The MAC of an AI command covers its payload. The integrator adds a freshness value against replay
  on the network, for example with AUTOSAR SecOC.
- The vehicle programme adds the safety analyses of the vehicle, the check with a MISRA checker that
  has the complete rule set, the qualification of the tools (ISO 26262-8, clause 11), the safety case
  and the certification.

## Build and test

Requirements: CMake 3.26 or later, GCC or Clang, and Python 3.10 or later for the tests;
`arm-none-eabi-gcc` 13 or later with newlib for the Cortex-M7.

```bash
# Tests on the host
cmake -B build/test -G Ninja -DNORXS_TARGET=TEST -DCMAKE_BUILD_TYPE=Debug
cmake --build build/test
ctest --test-dir build/test --output-on-failure --parallel 4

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

CI runs these checks as well:

| Command | Content |
|---|---|
| `python3 tools/check_mcdc.py` | MC/DC, needs GCC 14 |
| `python3 tools/mutate.py` | Every condition replaced by true and by false |
| `python3 tools/check_stack.py build/m7` | Need of stack of the Cortex-M7 image |
| `python3 tools/check_variables.py build/m7` | Every variable of the image is stored twice or listed with a reason |
| `tools/run_cppcheck.sh` | cppcheck with its MISRA rules, needs cppcheck 2.13 |

A scan for functions that allocate memory, in the source and in the image, and the comparison of the
bill of materials with the source tree are steps of the [workflow](.github/workflows/ci.yml).

After a change of `autosar/SafetySupervisor.arxml`, `python3 tools/generate_rte.py` writes the RTE
again. The test `rte_is_generated` fails if this step is left out.

## Documentation

| Document | Content |
|---|---|
| [Hazard analysis](docs/HARA_ASS_SEooC_001.md) | ISO 26262-3, safety goals, assumptions of use |
| [Safety requirements](docs/SRS_TRACEABILITY.md) | Requirement, implementation, test and CI job |
| [Component description](autosar/SafetySupervisor.arxml) | AUTOSAR ARXML: components, ports, runnables, modes and tasks |
| [Coverage record](docs/COVERAGE_DEVIATIONS.md) | MC/DC, decisions with one outcome and their reasons |
| [Compliance](docs/COMPLIANCE.md) | ISO/IEC 5230, ISO/IEC 18974, NIST CSF 2.0 |
| [Changelog](CHANGELOG.md) | Content of the version |

## Releases

Every release is built by GitHub Actions from a tagged commit whose checks have passed. It
contains the source archive, the bill of materials, the results of the tests, SHA-256 checksums,
and signed attestations of the origin and of the tests. To check a download:

```bash
sha256sum --check SHA256SUMS
gh attestation verify safety-supervisor-0.12.0.tar.gz --repo norxs-tech/safety-supervisor
gh attestation verify safety-supervisor-0.12.0.tar.gz --repo norxs-tech/safety-supervisor \
  --predicate-type https://in-toto.io/attestation/test-result/v0.1
```

The releases meet [SLSA Build Level 2](https://slsa.dev/spec/v1.2/build-track-basics#build-l2-hosted-build-platform)
through [GitHub artifact attestations](https://docs.github.com/en/actions/concepts/security/artifact-attestations).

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
