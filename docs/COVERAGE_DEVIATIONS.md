# Coverage Record

**Tools:** GCC 14.2, `-fcondition-coverage`, `tools/check_mcdc.py`
**Scope:** the modules in `src/` with unit tests, on the host.

| Decisions | Version 0.10.1 | Version 0.11.2 |
|---|---:|---:|
| With several conditions: conditions with MC/DC | 49 of 87 | **87 of 87** |
| With one condition: true and false | 116 of 166 | **152 of 169** |

CI runs the tool on every push. It fails if a condition is open that is not in the table below, and
also if a decision of the table is complete.

## Open decisions

All of them have one condition.

| File | Decision | Reason |
|---|---|---|
| `src/m7_rtos/cdd/ipc_ringbuffer/IPC_RingBuffer.c` | `if (E2E_P5Check(&IPC_E2E_Config[Channel], &IPC_E2E_CheckState[Channel],` | Configuration and length are constants that Profile 5 accepts. The branch protects against a wrong change of them |
| `src/m7_rtos/cdd/ipc_ringbuffer/IPC_RingBuffer.c` | `if (E2E_P5Protect(&IPC_E2E_Config[Channel], &IPC_E2E_ProtectState[Channel],` | As above |
| `src/m7_rtos/cdd/ipc_ringbuffer/IPC_RingBuffer.c` | `} while (cas_result != 0U);` | Repeats when `STREX` fails. The host build replaces `LDREX`/`STREX`, so this needs a test on the target |
| `src/m7_rtos/cdd/ipc_ringbuffer/IPC_RingBuffer.c` | `} while (cas_result != 0U);` | As above, in the function for reading |
| `src/m7_rtos/os/Sbst.c` | `if (Buffer[i] != 0x00000000UL) { fail = TRUE; }` | Needs RAM with a defect. Fault injection with a debugger on the target |
| `src/m7_rtos/os/Sbst.c` | `if (Buffer[i] != 0xFFFFFFFFUL) { fail = TRUE; }` | As above |
| `src/m7_rtos/os/Sbst.c` | `if (Buffer[i - 1U] != 0x00000000UL) { fail = TRUE; }` | As above |
| `src/m7_rtos/os/Sbst.c` | `if (Buffer[i - 1U] != 0xFFFFFFFFUL) { fail = TRUE; }` | As above |
| `src/m7_rtos/os/Sbst.c` | `if (Buffer[i] != 0x00000000UL) { fail = TRUE; }` | As above, last pass |
| `src/m7_rtos/swc/swc_safe_state_mgr/SwcSafeStateMgr.c` | `t = (t_norm < 0.0f) ? 0.0f : ((t_norm > 1.0f) ? 1.0f : t_norm);` | The time counts up from zero and is never negative |
| `src/m7_rtos/swc/swc_safe_state_mgr/SwcSafeStateMgr.c` | `t = (t_norm < 0.0f) ? 0.0f : ((t_norm > 1.0f) ? 1.0f : t_norm);` | As above, in the function for the deceleration |
| `src/m7_rtos/swc/swc_safe_state_mgr/SwcSafeStateMgr.c` | `if (decel < SSM_Cal_DecelMax_mps2)` | The ramp runs between two calibration values inside the limits. Reached only with another calibration |
| `src/m7_rtos/swc/swc_safe_state_mgr/SwcSafeStateMgr.c` | `if (decel > SSM_Cal_DecelInitial_mps2)` | As above |
| `src/m7_rtos/swc/swc_safe_state_mgr/SwcSafeStateMgr.c` | `if (val < lo) { result = lo; }` | The requested deceleration is a constant inside the limits |
| `src/m7_rtos/swc/swc_safe_state_mgr/SwcSafeStateMgr.c` | `else if (val > hi) { result = hi; }` | As above |
| `src/qnx_a53/app_idps/app_idps.c` | `if (IPC_RingBuffer_ProtectFrame(IPC_CHANNEL_A53_TO_M7, &diagFrame) == IPC_OK)` | Channel and frame are valid here. The function has no other error |
| `src/qnx_a53/app_idps/app_idps.c` | `if (result == 0)` | `pthread_mutex_init()` does not fail on the host |

## Check of the tests

Coverage shows that a condition was exercised, not that a test would notice an error in it. Each of
the 38 conditions that were open before was therefore replaced by a constant, one at a time. The tests
found every replacement; the tests of version 0.10.1 had found none.

The table of the rate limiter was checked in the same way with 20 errors in version 0.11.2, among them
wrong limits of the time after which an entry is used again. The tests found 19. The other one leaves out
the time stamp of a new entry; the refill that follows sets it before it is used.

## Not measured

- `Csm.c`, `OtaRollback_Port.c`, `Mpu_S32G_M7.c` and `startup_s32g_m7.c` have no unit tests on the host.
- Coverage on the target.
- The fitness of compiler and gcov for this purpose (ISO 26262-8, clause 11).
