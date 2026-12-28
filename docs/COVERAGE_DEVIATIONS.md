# Coverage Record

**Tools:** GCC 14.2 with `-fcondition-coverage`, `tools/check_mcdc.py`, `tools/mutate.py` \
**Modules:** all modules in `src/` with unit tests, on the host.

| Decisions | Result |
|---|---:|
| With several conditions: conditions with MC/DC | **139 of 139** |
| With one condition: true and false | **204 of 207** |

CI runs the tool on every push. It fails if a decision is incomplete and not in the table below, and
also if a decision of the table is complete.

## Decisions with one outcome

All of them have one condition.

| File | Decision | Reason |
|---|---|---|
| `src/m7_rtos/cdd/ipc_ringbuffer/IPC_RingBuffer.c` | `if (E2E_P5Check(&IPC_E2E_Config[Channel], &IPC_E2E_CheckState[Channel],` | Configuration and length are constants that Profile 5 accepts. The branch protects against a wrong change of them |
| `src/m7_rtos/cdd/ipc_ringbuffer/IPC_RingBuffer.c` | `if (E2E_P5Protect(&IPC_E2E_Config[Channel], &IPC_E2E_ProtectState[Channel],` | As above |
| `src/qnx_a53/app_idps/app_idps.c` | `if (IPC_RingBuffer_ProtectFrame(IPC_CHANNEL_A53_TO_M7, &frame) == IPC_OK)` | Channel and frame are valid here. The function has no other error |

## Check of the tests

Coverage shows that a condition was exercised. `tools/mutate.py` shows that a test depends on it.
Every condition is replaced by true and by false, one at a time, and the tests run again. They
notice **715 of 716** replacements.

CI runs this program on every push as well. It fails if a replacement stays unnoticed that is not in
the table below, and also if a replacement of the table is noticed.

| File | Condition | Replaced by | Reason |
|---|---|---|---|
| `src/qnx_a53/app_idps/app_idps.c` | `payload_len > CSM_CMAC_TRUNCATED_BYTES` | true | `Csm_MacVerify()` refuses the wrong length too, and the packet is dropped in both cases. The condition keeps the pointer to the MAC inside the packet |

## Scope

- The record covers the unit tests on the host. The vehicle programme repeats them with its compiler
  and processor, and adds the qualification of the tools (ISO 26262-8, clause 11).
- `Csm_Port.c`, `OtaRollback_Port.c` and `VehicleIo_Port.c` belong to the integrator, who tests them
  with the hardware.
- `Mpu_S32G_M7.c` and `startup_s32g_m7.c` are checked by review and in the linked image.
