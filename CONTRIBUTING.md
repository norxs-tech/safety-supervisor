# Contributing to norxs Autonomous Safety-Supervisor Gateway

Thank you for your interest in contributing to the norxs Autonomous
Safety-Supervisor Gateway SEooC reference implementation. Because this targets
ISO 26262 ASIL D, contributions are held to a higher standard than typical
open-source projects.

## License Agreement

By submitting a pull request, you agree to two licenses for your contribution:

1. Everybody receives it under the **norxs Reference Implementation License v1.0** (see `LICENSE`).
2. norxs Technology LLC receives a perpetual, worldwide, irrevocable, royalty-free license to use,
   modify, sublicense and distribute it under other terms as well, including those of a commercial
   license.

You keep the copyright. Submit your own work only. If your employer holds rights to the code you
write, you need its permission first.

## Coding Standards (Mandatory)

### MISRA C:2023 / AUTOSAR R25-11

| Rule | Requirement |
|------|-------------|
| No dynamic memory | `malloc`, `calloc`, `realloc`, VLAs are forbidden. Use static arrays. |
| No recursion | All call graphs must be statically bounded. No function may call itself directly or indirectly. |
| One exit | No `goto`. A function has one `return`, at its end. |
| AUTOSAR naming | Module prefix + type suffix: `WdgM_CheckpointReached()`, `Dem_EventIdType`. |
| MemMap sections | Calibration values, and the variables of a safety component, are placed with the sections of `MemMap.h`. |
| Variables | What is kept from one cycle to the next is stored twice, see below. |
| No implicit conversions | Explicit casts required. Use `(uint32)` not C-style silent promotion. |
| Function prototypes | Every public function has a prototype in a header with full Doxygen. The prototypes of the runnables are generated. |

`tools/run_cppcheck.sh` checks the source with cppcheck and the MISRA rules that it knows, and CI
accepts no finding. A deviation needs an entry in `tools/cppcheck_suppressions.txt`: the rule and its
category, the reason, and each file that it is for. Change the code first; a deviation is for
constructs that the hardware, the C standard or AUTOSAR prescribes.

### Doxygen Header (Required in Every File)

```c
/**
 * =====================================================================================
 * @file        [filename]
 * @brief       [What the file does and what its user has to know]
 * @project     Autonomous Safety-Supervisor Gateway (SEooC)
 * @standards   ISO 26262-6 ASIL D, AUTOSAR R25-11, [applicable standards]
 * @author      norxs-lab
 * @copyright   (c) 2026 norxs Technology LLC. All rights reserved.
 * @license     SPDX-License-Identifier: LicenseRef-norxs-RI-1.0
 * @note        Reference implementation, see "Status and limitations" in README.md.
 * =====================================================================================
 */
```

### WdgM Checkpoint Instrumentation

Every new runnable or periodic task must instrument WdgM checkpoints:

```c
(void)WdgM_CheckpointReached(WDGM_SE_MY_SWC, WDGM_CP_MY_SWC_ENTRY);
/* ... task body ... */
(void)WdgM_CheckpointReached(WDGM_SE_MY_SWC, WDGM_CP_MY_SWC_EXIT);
```

Minimum: ENTRY and EXIT. Add intermediate checkpoints for any computation
exceeding 2 ms to enable deadline supervision.

Every checkpoint has one row in `WdgM_CheckpointConfig` with the only checkpoint that may come
before it. Every entity has one row in `WdgM_EntityConfig` with the number of its checkpoints in
10 ms and its deadline.

### Components, Ports and Tasks

Components, ports, runnables, modes and tasks are described in `autosar/SafetySupervisor.arxml`. The
files in `src/m7_rtos/rte` are generated from it and never edited:

1. Change the ARXML file.
2. Run `python3 tools/generate_rte.py`. It refuses every element and every setting that it does not
   support.
3. Commit the ARXML file and the generated files together. The test `rte_is_generated` compares them.

Validate the ARXML file with the schema `AUTOSAR_00054.xsd` of the AUTOSAR release R25-11 before you
submit it, for example with `xmllint --noout --schema AUTOSAR_00054.xsd autosar/SafetySupervisor.arxml`.
The schema is available from AUTOSAR. Its terms of use do not allow a copy in this repository.

### DEM Events

Every new fault condition must have a corresponding DTC entry:

1. Add `DEM_EVENT_MY_FAULT ((Dem_EventIdType)0xCXYZU)` to `Dem.h`, and a row to `Dem_EventTable`
2. Document the DTC in `CHANGELOG.md` and the HARA if a new hazard applies
3. Call `Dem_SetEventStatus()` + `Dem_SetFreezeFrameData()` at fault detection

### Variables that are Stored Twice

State that a component keeps from one cycle to the next is stored as value and bitwise inverse. The
component loads it at the start of a runnable, works on the local copy and stores it at the end:

```c
static volatile SA_StateType SA_State;
static volatile SA_StateType SA_State_Inverse;

if (SafeData_Load((uint8 *)&state, (volatile uint8 *)&SA_State,
                  (volatile uint8 *)&SA_State_Inverse, (uint32)sizeof(state)) == FALSE)
{
    /* A bit has flipped: start state, report DEM_EVENT_DATA_CORRUPTED, safe state */
}
/* ... */
SafeData_Store((volatile uint8 *)&SA_State, (volatile uint8 *)&SA_State_Inverse,
               (const uint8 *)&state, (uint32)sizeof(state));
```

The second copy has the name of the first one with the ending `_Inverse`. `tools/check_variables.py`
looks for this pair in the linked image. A variable without it needs a row with its reason there.

## Testing Requirements

- Every new algorithm must have a host-native unit test in the `TEST` CMake target
- The tests must notice a wrong condition: `tools/mutate.py` replaces every condition by true and by
  false. An exception needs a row with its reason in `docs/COVERAGE_DEVIATIONS.md`
- A test of stored data flips every bit of it
- Run the full CI pipeline locally before submitting:

```bash
# Unit tests with sanitizers
cmake -B build/test -DNORXS_TARGET=TEST -DCMAKE_BUILD_TYPE=Debug
cmake --build build/test --parallel
ctest --test-dir build/test --output-on-failure --parallel 4

# MC/DC (needs GCC 14), and every condition replaced by true and by false
python3 tools/check_mcdc.py
python3 tools/mutate.py

# M7 cross-compile check
cmake -B build/m7 -DNORXS_TARGET=M7 -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_TRY_COMPILE_TARGET_TYPE=STATIC_LIBRARY \
  -DCMAKE_C_COMPILER=arm-none-eabi-gcc \
  -DCMAKE_OBJCOPY=arm-none-eabi-objcopy \
  -DCMAKE_SIZE=arm-none-eabi-size
cmake --build build/m7 --parallel

# Stack and variables of the image
python3 tools/check_stack.py build/m7
python3 tools/check_variables.py build/m7

# Static analysis
tools/run_cppcheck.sh
```

## Pull Request Checklist

- [ ] Compiles with `arm-none-eabi-gcc -Werror` (zero warnings)
- [ ] `tools/run_cppcheck.sh` without a finding; a new deviation is recorded with its reason
- [ ] `tools/check_stack.py` and `tools/check_variables.py` without a finding
- [ ] New DEM events added to `Dem.h` DTC catalog with correct ID range
- [ ] WdgM checkpoints added for any new runnable (ENTRY + EXIT minimum), with their predecessors
- [ ] New state stored twice with `SafeData_Store()` and checked with `SafeData_Load()`
- [ ] ARXML file valid, and the RTE generated again after a change of it
- [ ] HARA impact assessed: note in PR if any new hazard is introduced
- [ ] `CHANGELOG.md` updated
- [ ] Doxygen header present in every new file
- [ ] Unit test added for every new algorithm, `tools/mutate.py` without a finding

## What We Will Not Accept

- Dynamic memory allocation of any kind
- Changes that widen the safety envelope without a corresponding HARA update
- Register address changes without a reference to the NXP S32G Reference Manual
  section number in a comment
- Removal or weakening of the check of variables that are stored twice

## Security Issues

**Never report security vulnerabilities through public GitHub issues or pull
requests.** Follow the coordinated disclosure process in [SECURITY.md](SECURITY.md)
(security@norxs.com, subject prefix `[SECURITY]`).

## License Compliance for Contributions (ISO/IEC 5230)

- Contributions must be your original work; third-party code (including
  copy-pasted snippets) is not accepted into this repository, it has a
  zero-third-party-dependency policy verified by the SBOM gate in CI.
- Every new `.c`/`.h` file must carry the standard norxs Doxygen header
  (`@file`, `@brief`, `@author`, `@copyright`, `@standards`), enforced by the
  `compliance-scan` CI job.
- After adding, removing, or modifying files, regenerate the SBOM and commit it:
  `python3 tools/generate_sbom.py`. The `supply-chain-compliance` CI job fails if a
  file is missing, or if a checksum differs.

## Contact

Technical questions: open an issue. License and safety work products: contact@norxs.com.

(c) 2026 norxs Technology LLC
