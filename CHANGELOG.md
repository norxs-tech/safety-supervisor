# Changelog

All notable changes are listed here. The versions follow
[Semantic Versioning](https://semver.org/).

## [0.10.1] - 2026-12-22

- License: compiling and running the software for evaluation is permitted.

## [0.10.0] - 2026-12-22

### Security

- E2E Profile 5 and Profile 22 follow the wire format of AUTOSAR PRS_E2EProtocol and are tested
  against the example vectors of the specification. The CRC covers the whole frame.
- `IPC_RingBuffer`: every field of a frame is protected with Profile 5 and a Data ID per
  channel. Repeated and missing frames are reported; a rejected frame leaves the channel.
- `app_idps`: a command needs a valid MAC, a datagram holds exactly one message, and the
  service ID is read in network byte order.
- `OtaRollback`: a new image is started only after a check of its signature by the port of the
  integrator, and is committed after 25 boots.

### Added

- `VD_SetRoadFriction()`: input for an estimate of the available road friction.
- `VD_SetRawSensors()`: input for the sensor values. Without valid values no command is released.
- Tests for the arbitrator, vehicle dynamics, OTA and the firewall library, 13 groups in all. The
  limit for the line coverage in CI is 90 % and includes the safety components.
- `unit_tests --trace` and `tools/plot_results.py`: the figures of the README are drawn from the
  output of the components. The test `readme_figures` compares them.
- Releases with source archive, bill of materials, checksums and an attestation of origin.
- SPDX license identifier in every source file, checked in CI.

### Changed

- `SwcSafetyArbitrator`: the permitted steering angle follows from speed and friction at every
  speed; the fixed smallest angle is removed. A request outside the envelope is limited in the
  same cycle. In the safe state the last permitted angle is held and returned to zero without a
  step.
- `E2E_P5ConfigType`, `E2E_P22ConfigType` and the state types; `E2E_P22Protect` and
  `E2E_P22Check` take the length of the frame; new functions `E2E_*Init`.
- OTA hardware access is in `OtaRollback_Port.c`, which the integrator replaces.
- The Cortex-A53 target is a library and does not need a QNX header.
- Hazard analysis: ASIL according to ISO 26262-3, Table 4, next to the ASIL of the element.

### Fixed

- `SwcSafetyArbitrator`: values that are not finite numbers are rejected.
- `WdgM`: deadline supervision uses the OS tick; the status EXPIRED stays until the reset. The
  safe state manager reports every expected checkpoint in all states.
- Counters for sensor faults saturate; the time limit of the safe state starts with its entry.
- Base address and timeout value of the SWT.

## Withdrawn versions

Versions 0.9.0 to 0.9.2 (June 2026) contain defects in safety and security functions and must not
be used.
