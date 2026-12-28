# Compliance Statement: norxs Autonomous Safety-Supervisor Gateway (SEooC)

Document: ASS-SEooC-COMP-001 · Version 0.12.0 · 2026-12-28
Owner: norxs Technology LLC, Open Source Program Office (contact@norxs.com)

This document states how this repository implements the norxs Technology LLC
compliance program for **OpenChain ISO/IEC 5230:2020** (open source license
compliance), **OpenChain ISO/IEC 18974:2023** (open source security assurance),
and the **NIST Cybersecurity Framework (CSF) 2.0**.

## 1. OpenChain ISO/IEC 5230:2020: License Compliance

| ISO/IEC 5230 requirement | Implementation in this repository |
|---|---|
| 3.1.1 Policy | This document, `LICENSE` (norxs RI License v1.0) and `NOTICE` |
| 3.1.2 Competence | The person responsible for the program holds TÜV certificates in functional safety and automotive cybersecurity |
| 3.1.3 Awareness | `CONTRIBUTING.md`, section "License Compliance for Contributions" |
| 3.1.4 Program scope | All public repositories of the `norxs-tech` GitHub organization |
| 3.1.5 License obligations | Inbound: **no third-party source is incorporated** (checked by the SBOM and the header scan in CI). Outbound: norxs RI License v1.0 with an attribution requirement (section 4 of `LICENSE`) |
| 3.2.1 Access | License inquiries: contact@norxs.com or the contact form at https://www.norxs.com/ |
| 3.3.1 Bill of materials | SPDX 2.3 SBOM at `sbom/safety-supervisor.spdx.json` with SHA-1 and SHA-256 per file; CI job `supply-chain-compliance` compares version, file list and checksums with the source tree on every push and pull request |
| 3.3.2 License compliance | One license for the whole code; the CI job checks the copyright and license header of every source file |
| 3.4.1 Compliance artifacts | SBOM, `NOTICE` and `LICENSE` are part of the repository |
| 3.6.1 Conformance | Self-certified by norxs Technology LLC |

**Bill of Materials summary:** this codebase consists exclusively of original
norxs source files. There are **zero third-party runtime dependencies**. The only
external code reaching the delivered binary is compiler runtime support
(libgcc / newlib libm and syscall stubs) linked under their respective GCC/newlib
linking exceptions, documented in `NOTICE`.

## 2. OpenChain ISO/IEC 18974:2023: Security Assurance

| ISO/IEC 18974 requirement | Implementation in this repository |
|---|---|
| 4.1.1 Policy | `SECURITY.md`: coordinated vulnerability disclosure; acknowledgement within 2 business days, first assessment within 10 business days, progress at least every 14 days |
| 4.1.2 Competence | The person responsible for the program holds the certificate Automotive Cybersecurity Professional (TÜV), ISO/SAE 21434 |
| 4.1.3 Awareness | `CONTRIBUTING.md`, sections "Coding Standards" and "Security Issues" |
| 4.1.4 Program scope | All public repositories of the `norxs-tech` GitHub organization |
| 4.1.5 Standard practice implementation | cppcheck with its MISRA rules, and CodeQL; ASan and UBSan on all unit tests, check of the stack and of the variables in the linked image, `-Werror`, `-fstack-protector-strong`; triage, CVSS scoring and 90-day disclosure per `SECURITY.md` |
| 4.2.1 Access | security@norxs.com, subject `[SECURITY]`, acknowledged within 2 business days (`SECURITY.md`) |
| 4.3.1 Software bill of materials | SPDX 2.3 SBOM; no third-party components at run time |
| 4.3.2 Security assurance | Dependabot for the workflow actions; the CI logs and reports are kept as artifacts of the run |

## 3. NIST Cybersecurity Framework 2.0 Mapping

| CSF 2.0 Function | Category (examples) | Repository implementation |
|---|---|---|
| **GOVERN (GV)** | GV.PO policy, GV.RR roles | This compliance statement; `SECURITY.md` ownership; PR template review gates; rules for the branch `main` |
| **IDENTIFY (ID)** | ID.AM asset management | SPDX SBOM enumerates every file with checksums; `docs/HARA_ASS_SEooC_001.md` identifies the item, boundary, and assets; interfaces for IPC, OTA and diagnostics listed as input for a TARA |
| **PROTECT (PR)** | PR.DS data security, PR.PS platform security | E2E Profile 5 integrity on all IPC frames; CMAC-AES-128 frame authentication via HSE; OTA bank decision that requires a signature check by the integrator's port, with rollback (UN R156); MPU-isolated memory regions; no dynamic allocation; stack canaries |
| **DETECT (DE)** | DE.CM continuous monitoring | A53 firewall (rate limit, allow-list of SOME/IP services, MAC verification, UN R155, 7.3.7); WdgM alive, deadline and logical supervision; age of commands and sensor samples; 20 diagnostic events with freeze frames |
| **RESPOND (RS)** | RS.MA incident management | Safe state within 20 ms of a violation, and after a flipped bit in a variable of the safety chain; `SECURITY.md` coordinated disclosure workflow for externally reported issues |
| **RECOVER (RC)** | RC.RP recovery planning | Dual-bank OTA rollback to last-known-good firmware on health-gate failure; hardware-watchdog-driven reset to defined safe state |

## 4. Verification

The CI pipeline (`.github/workflows/ci.yml`) enforces this statement on every
push and pull request:

1. `unit-tests` and `release-tests`: 18 groups of tests on the host under ASan/UBSan, on x86_64 and
   aarch64, and the test of the RTE generator; JUnit report artifact
2. `mcdc` and `test-strength`: MC/DC, and every condition replaced by true and by false
3. `build-m7`: strict `-Werror` ASIL D cross-compile, ELF/HEX/MAP artifacts
4. `build-a53`: strict `-Werror` AArch64 compile of the firewall library
5. `stack-analysis`: need of stack, recursion, variables, and functions for memory allocation in the
   linked image
6. `misra-lint`: cppcheck with its MISRA rules; deviations are recorded with their files and reasons
7. `compliance-scan`: scan of the source for memory allocation, and file headers
8. `supply-chain-compliance`: SPDX SBOM compared with the source tree, copyright and license in every
   source file, presence of `SECURITY.md`, `NOTICE` and `LICENSE`

(c) 2026 norxs Technology LLC
