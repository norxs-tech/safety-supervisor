# Hazard Analysis and Risk Assessment: Safety Supervisor

**Document:** ASS-SEooC-HARA-001, version 0.12.0, 2026-12-28 \
**Method:** ISO 26262-3:2018, clause 6 \
**Element:** norxs Autonomous Safety-Supervisor Gateway, developed as a safety element out of context (SEooC)

## 1. Item Definition

The Autonomous Safety-Supervisor Gateway is a Safety Element out of Context (SEooC)
for the zonal architecture of an automated vehicle. It checks every driving command that a
perception computer calculates before the command reaches the actuators of the chassis.

**Item Boundary:**
- IN: driving commands (steering angle, acceleration, yaw rate) via Ethernet SOME/IP / DDS
- IN: chassis sensor data (wheel speed, yaw rate, lateral acceleration)
- IN: estimate of the available road friction
- IN: request of the integrator to end the safe state
- OUT: chassis commands (to EPS, eBrake, Powertrain): the permitted command of the driving
  function, or the command of the safe state
- OUT: diagnostic events (to vehicle OBD system)

## 2. Hazard Analysis

| ID   | Hazard Description                          | Operational Situation        |
|------|---------------------------------------------|------------------------------|
| H-01 | Unintended lateral deviation (steer fault)  | Highway at v > 100 km/h     |
| H-02 | Unintended acceleration / failure to brake  | Urban intersection           |
| H-03 | Loss of control (yaw instability)           | High-speed cornering on wet  |
| H-04 | Delayed safe state entry (latency fault)    | Emergency brake scenario     |
| H-05 | Corrupted AI command injection (cyber)      | Any operational situation    |
| H-06 | Firmware replacement with malicious image   | OTA update window            |

## 3. Risk Assessment

| Hazard | Severity (S) | Exposure (E) | Controllability (C) | ASIL (ISO 26262-3 Table 4) | ASIL of this SEooC | Safety Goal               |
|--------|-------------|--------------|---------------------|----------------------------|--------------------|---------------------------|
| H-01   | S3          | E4           | C3                  | ASIL D                     | ASIL D             | SG-01: steering angle |
| H-02   | S3          | E4           | C2                  | ASIL C                     | ASIL D             | SG-02: acceleration |
| H-03   | S3          | E3           | C3                  | ASIL C                     | ASIL D             | SG-03: yaw rate |
| H-04   | S3          | E4           | C3                  | ASIL D                     | ASIL D             | SG-04: safe state in time |
| H-05   | S3          | E4           | C3                  | ASIL D                     | ASIL D             | SG-05: authentic commands |
| H-06   | S3          | E1           | C3                  | ASIL A                     | ASIL B             | SG-06: authentic firmware |

The arbitration path is one software element, so all goals that it serves are developed to its
highest ASIL. H-06 is raised by one level because an update can affect a whole fleet.

## 4. Safety Goals

| ID    | Safety Goal                                                            | ASIL   | FTTI   |
|-------|------------------------------------------------------------------------|--------|--------|
| SG-01 | The system shall limit the steering angle to what speed and road friction permit | ASIL D | 20 ms   |
| SG-02 | The system shall reject acceleration commands outside the physical bounds | ASIL D | 20 ms   |
| SG-03 | The system shall limit the yaw rate to prevent a rollover | ASIL D | 20 ms   |
| SG-04 | The system shall enter the safe state within 20 ms of a violation | ASIL D | 20 ms   |
| SG-05 | The system shall reject AI commands with failed MAC verification       | ASIL D | 1 ms    |
| SG-06 | The system shall verify firmware integrity before OTA activation       | ASIL B | N/A    |

The fault tolerant time interval (FTTI) of 20 ms equals two cycles of the 10 ms task.

## 5. Functional Safety Requirements (FSR) → Software Safety Requirements (SSR)

### SG-01 → FSR-01 → SSR-01
**SSR-01:** The arbitrator shall calculate the permitted steering angle every 10 ms from speed
and road friction with the single-track model, and shall never pass on a larger angle.

**Mechanism:** SA_ComputeMaxSteerAngle_deg() in SwcSafetyArbitrator.c
**Verification:** Unit test `safety_arbitrator_test`

### SG-04 → FSR-04 → SSR-04
**SSR-04:** The safe state shall be entered within two cycles of the 10 ms task after a violation
(debounce of 2 cycles, 20 ms). The steering returns to zero without a step, and the vehicle brakes.
This meets the FTTI of SG-04.

**Mechanism:** SA_IsInsideEnvelope() in SwcSafetyArbitrator.c, SSM_Run10ms() in SwcSafeStateMgr.c
**Verification:** Unit tests `safety_arbitrator_test`, `safe_state_mgr_test` and `safety_chain_test`;
timing on the target by the integrator

**SSR-04a, loss of commands:** The perception computer and the supervisor have clocks of their own,
so a command can be missing in one cycle without a fault. The last command shall therefore be used in
one more cycle, and the safe state shall begin with the third cycle. This is 21 to 30 ms after the
last command. The next one was due 10 ms after it, so the safe state begins 11 to 20 ms after the
violation, inside the FTTI of SG-04.

**Mechanism:** SA_ReadCommand() in SwcSafetyArbitrator.c
**Verification:** Unit test `safety_chain_test`, with the last command at every millisecond of a cycle

### SG-05 → FSR-05 → SSR-05
**SSR-05:** All AI Command Service (0x1235) SOME/IP packets shall be verified via
CMAC-AES-128 using HSE before forwarding to M7 safety core via IPC.

**Mechanism:** IDPS_VerifyMac() → Csm_MacVerify() → HSE
**Verification:** Unit test `idps_firewall_test` (missing, wrong and valid MAC); penetration test on
the target by the integrator, including replay

## 6. Measures in the Software

| Measure                          | Location                    | Purpose (ISO 26262-6, clause 7 and annex D) |
|----------------------------------|-----------------------------|---------------------|
| Variables stored twice (x, ~x)   | SafeData.c                  | Integrity of the data |
| Test of the DTCM after a reset   | Sbst_March.h                | Integrity of the memory |
| Memory spatial isolation (MPU)   | s32g_m7_safety.ld + MemMap  | Freedom from interference, memory |
| Alive, deadline and logical supervision | WdgM.c checkpoints   | Monitoring of the program execution |
| Age of commands and sensor samples | SwcSafetyArbitrator.c, SwcVehicleDynamics.c | Freedom from interference, exchange of information |
| E2E Protection Profile 5         | E2E.c / IPC_RingBuffer.c    | Freedom from interference, exchange of information |
| MISRA C:2023 as guideline        | All sources                 | Coding guideline (clause 5) |
| No dynamic memory allocation     | s32g_m7_safety.ld (no heap) | Design principle of the units (clause 8) |
| Hardware watchdog service        | WdgM_MainFunction()         | External monitoring |
| Freeze frame / DEM logging       | Dem_SetFreezeFrameData()    | Detection and record of errors |

## 7. Assumptions of Use (AoU): SEooC Integration Requirements

The integrator shall make sure that the following assumptions hold.

| ID | Assumption |
|---|---|
| AoU-01 | The M7 10 ms safety task shall be the highest-priority OS task (no preemption). |
| AoU-02 | Shared SRAM IPC region shall be mapped as non-cached in both A53 MMU and M7 MPU. |
| AoU-03 | The HSE shall run the firmware of NXP. The integrator shall install a CMAC-AES-128 key for the AI commands, and implement Csm_Port.c with the handles of the keys and the two identifiers of the firmware. |
| AoU-04 | The hardware watchdog (SWT) resets the device 50 ms after its last service; the supervisor sets and locks this time. Every actuator shall take its safe state when no valid chassis command comes, also during the start of the device. |
| AoU-05 | The integrator shall show that the accuracy of the sensors fits the thresholds of the plausibility checks (SwcVehicleDynamics.h) and the margin of 30 % of the envelope. |
| AoU-06 | The integrator shall implement the OTA port, including the signature check of a new image with the public key of the updates. The default port accepts no image. |
| AoU-07 | The perception computer shall send a command with the service 0x1235 every 10 ms. The network process of the integrator shall pass commands on to the safety core from this service only, because the firewall checks a MAC for no other one. |
| AoU-08 | An estimate of the available road friction shall come on the port RoadFriction at least every 100 ms. Without it the supervisor uses the friction in use, which is a lower bound and restricts the steering more than necessary. |
| AoU-09 | The integrator shall implement VehicleIo_Port.c. In every 10 ms cycle it shall write a new sample of the sensors to the port RawSensors. It shall send a chassis command to the actuators only if the port ChassisCommand has a new and valid one. |
| AoU-10 | The boot firmware shall initialize the memories with error correction before it starts the image. The start-up time of the ECU shall include the 573,440 accesses of the memory test in Reset_Handler(); a watchdog that the boot firmware has started shall allow this time. |
| AoU-11 | Channel 1 of the message unit MU 1 of the HSE shall belong to this driver alone, and the HSE shall have access to the memory region SRAM_HSE. Another unit is selected with CSM_HSE_MU_BASE_ADDR. |
| AoU-12 | The boot firmware shall set the core clock that OS_CORE_CLOCK_HZ names, 400 MHz by default. The tick of the scheduler and all deadlines depend on it. |
| AoU-13 | Commands and measured values shall give the steering angle at the front wheels. The lock angle, 36 degrees by default (540 degrees at the steering wheel with a ratio of 15:1), and the dimensions in SwcVehicleDynamics.h shall be those of the vehicle. |
| AoU-14 | The integrator shall decide when the safe state may end, and request it on the port ReleaseRequest. The supervisor never ends it on its own. |

*The HARA of a vehicle programme supersedes this document.*
