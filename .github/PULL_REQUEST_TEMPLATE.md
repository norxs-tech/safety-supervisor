## Summary

<!-- What does this change do, and why? -->

Closes #

## Checklist

- [ ] No heap allocation, no recursion, no variable-length array (`tools/check_stack.py`)
- [ ] A new runnable has its watchdog checkpoints with their predecessors, at least at entry and exit
- [ ] State that is kept between two cycles is stored twice (`tools/check_variables.py`)
- [ ] The RTE has been generated again after a change of the ARXML file
- [ ] A new fault has an event in `Dem.h`; the effect on the hazard analysis is described above
- [ ] New or changed behavior has a test that fails without the change (`tools/mutate.py`)
- [ ] All tests pass with AddressSanitizer and UndefinedBehaviorSanitizer, the Cortex-M7 image builds without a warning
- [ ] `CHANGELOG.md` is updated
- [ ] `NOTICE` and the bill of materials are updated (`python3 tools/generate_sbom.py`)

Please report vulnerabilities in private, see `SECURITY.md`.
