# Changelog

The versions follow [Semantic Versioning](https://semver.org/).

## [0.12.0] - 2026-12-28

This release replaces all earlier ones.

- Envelope for steering angle and yaw rate from speed and road friction, and fixed bounds for the
  acceleration, checked every 10 ms. A steering request outside the envelope is limited in the same
  cycle. The second one in a row, or another value outside its bounds, leads to the safe state.
- Safe state: return of the steering on a cubic curve within 500 ms, braking to standstill. It ends
  only with a request of the integrator on the port `ReleaseRequest`.
- Age of every command and every sensor sample. The stop begins 21 to 30 ms after the last command.
- Variables of the safety chain, of the scheduler and of the watchdog manager stored twice, as value
  and bitwise inverse.
- E2E Profile 5 and Profile 22, and a ring buffer in shared memory between the cores.
- Alive, deadline and logical supervision of the runnables, and the hardware watchdog with 50 ms.
- Seven memory regions of the MPU, and a start-up test of the whole DTCM, the vector table and the
  FPU.
- 20 diagnostic events with the status byte of ISO 14229-1 and eight freeze frames.
- CMAC-AES-128, AES-256-CBC and random numbers of the HSE.
- Trial boot of a new firmware on request, commit after 25 boots, return after a watchdog reset.
- Firewall library for the Cortex-A53: allow-list, message authentication, length check and rate
  limit.
- Component description in AUTOSAR ARXML, and a generator that writes the RTE from it.
- Ports for the integrator: `VehicleIo_Port.c`, `Csm_Port.c` and `OtaRollback_Port.c`.
- 18 groups of unit tests with ASan and UBSan, on x86_64 and aarch64. They cover 100 % of the lines,
  100 % of the functions and 99.6 % of the branches. MC/DC: 139 of 139 conditions in decisions with
  several conditions. With every condition replaced by true and by false, the tests notice 715 of
  716 replacements.
- Linked image for the Cortex-M7. It needs at most 956 of 16,384 bytes of stack, and has no recursion
  and no heap.
- Source archive, SPDX bill of materials, results of the tests, SHA-256 checksums, and signed
  attestations of the origin and of the tests.

## Earlier versions

Versions before 0.12.0 are withdrawn and must not be used: some of them contain defects in safety and
security functions.
