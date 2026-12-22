# Security Policy: norxs Technology LLC

norxs Technology LLC operates an Open Source Security Assurance program conformant
with **OpenChain ISO/IEC 18974:2023** and aligned with the **NIST Cybersecurity
Framework (CSF) 2.0** and NIST SP 800-216 (Federal Vulnerability Disclosure
Guidelines). This policy applies to all norxs public repositories, including this
Autonomous Safety-Supervisor Gateway (SEooC) reference implementation.

## Supported Versions

| Version | Supported |
|---------|-----------|
| 0.10.x | Yes |
| < 0.10 | No, please update |

## Reporting a Vulnerability

Please do not open a public issue for a vulnerability.

| Channel | Address |
|---------|---------|
| Email (preferred) | **security@norxs.com**: subject line prefix `[SECURITY]` |
| Web form | https://www.norxs.com/ → Contact → topic "Security Vulnerability Reporting" |
| GitHub | *Security* tab → *Report a vulnerability* |

Please include, where possible:

1. Affected file(s), function(s), and version/commit hash
2. Vulnerability class (e.g. CWE identifier) and an impact assessment
3. Reproduction steps, proof-of-concept, or failing test case
4. Suggested remediation, if known
5. Whether you wish to be credited in the advisory

## Coordinated Disclosure Process & Service Levels

| Phase | Target |
|-------|--------|
| Acknowledgement of report | within **2 business days** |
| Triage & severity assessment (CVSS v3.1) | within **10 business days** |
| Status updates to reporter | at least every **14 days** |
| Fix or documented mitigation for Critical/High | within **90 days** of triage |
| Public advisory | coordinated with reporter; default 90-day disclosure window |

norxs will not pursue legal action against researchers who act in good faith,
avoid privacy violations and service disruption, and follow this coordinated
disclosure process.

## Scope Notes for This Repository

This repository is a reference implementation, developed as a safety element out of
context. Reports are handled in the same way as for a product. The following parts are of
particular interest:

- E2E protection bypass (CRC/counter weaknesses): `src/m7_rtos/bsw/e2e/`
- IPC ring buffer memory-safety or TOCTOU issues: `src/m7_rtos/cdd/ipc_ringbuffer/`
- Crypto service misuse (HSE interface): `src/m7_rtos/bsw/csm/`
- OTA rollback logic flaws (UN R156): `src/m7_rtos/bsw/OtaRollback.c`
- IDPS filter evasion: `src/qnx_a53/app_idps/`

Out of scope: vulnerabilities requiring physical access to a debug port on
hardware the attacker already controls; findings in third-party toolchains.

## Security Assurance Measures in This Repository

- **Known-vulnerability awareness:** the repository has **zero third-party
  runtime dependencies** (see `sbom/`); toolchain components used in CI are
  pinned to Ubuntu LTS package streams and rebuilt on every run.
- **Static analysis:** cppcheck gate in CI (`misra-lint` job) with documented
  deviation records (`tools/cppcheck_suppressions.txt`).
- **Dynamic analysis:** all unit tests execute under AddressSanitizer and
  UndefinedBehaviorSanitizer (`unit-tests` job).
- **Architectural mitigations:** zero heap allocation, bounded stacks (CI-gated
  `.su` analysis), E2E-protected IPC, MPU-isolated SWC memory regions,
  hardware-watchdog-enforced safe state.
- **SBOM:** SPDX 2.3 document maintained at `sbom/` and validated in CI
  (`supply-chain-compliance` job).

## Security Contact

norxs Technology LLC · 30 N Gould St Ste N, Sheridan, WY 82801 US
security@norxs.com · https://www.norxs.com/
