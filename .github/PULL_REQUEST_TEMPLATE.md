## Summary

<!-- What does this change do, and why? -->

Closes #

## Checklist

- [ ] No heap allocation, no recursion, no variable-length array; the stack of every function is bounded
- [ ] A new runnable has its watchdog checkpoints, at least at entry and exit
- [ ] State that decides about safety uses `ASIL_D_REDUNDANT_VAR` and is checked before use
- [ ] A new fault has an event in `Dem.h`; the effect on the hazard analysis is described above
- [ ] New or changed behaviour has a test that fails without the change
- [ ] All tests pass with AddressSanitizer and UndefinedBehaviorSanitizer, the Cortex-M7 image builds without a warning
- [ ] `CHANGELOG.md` is updated
- [ ] `NOTICE` and the bill of materials are updated (`python3 tools/generate_sbom.py 0.10.0`)

Please report vulnerabilities in private, see `SECURITY.md`.
