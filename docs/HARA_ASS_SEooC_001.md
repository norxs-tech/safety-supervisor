# Hazard Analysis and Risk Assessment: Safety Supervisor

**Document:** ASS-SEooC-HARA-001, version 0.10.1, 2026-12-22 \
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
- OUT: arbitrated chassis commands (to EPS, eBrake, Powertrain)
- OUT: safe state commands (to all chassis ECUs)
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

**Mechanism:** SA_EnterSafeState() + SwcSafeStateMgr STATE_ACTIVE_RETURN
**Verification:** Unit test `safety_arbitrator_test`; timing on the target by the integrator

### SG-05 → FSR-05 → SSR-05
**SSR-05:** All AI Command Service (0x1235) SOME/IP packets shall be verified via
CMAC-AES-128 using HSE before forwarding to M7 safety core via IPC.

**Mechanism:** IDPS_VerifyMac() → Csm_MacVerify() → HSE MU0
**Verification:** Unit test `idps_firewall_test` (missing, wrong and valid MAC); penetration test on
the target by the integrator, including replay

## 6. Measures in the Software

| Measure                          | Location                    | Purpose (ISO 26262-6, clause 7 and annex D) |
|----------------------------------|-----------------------------|---------------------|
| Bitwise redundancy (x, ~x)       | SwcSafetyArbitrator.c       | Integrity of the data |
| Memory spatial isolation (MPU)   | s32g_m7_safety.ld + MemMap  | Freedom from interference, memory |
| Alive and deadline supervision   | WdgM.c checkpoints          | Monitoring of the program execution |
| E2E Protection Profile 5         | E2E.c / IPC_RingBuffer.c    | Freedom from interference, exchange of information |
| MISRA C:2023 as guideline        | All M7 sources              | Coding guideline (clause 5) |
| No dynamic memory allocation     | CMakeLists (no heap)        | Design principle of the units (clause 8) |
| Hardware watchdog service        | WdgM_MainFunction()         | External monitoring |
| Freeze frame / DEM logging       | Dem_SetFreezeFrameData()    | Detection and record of errors |

## 7. Assumptions of Use (AoU): SEooC Integration Requirements

The integrator shall make sure that the following assumptions hold.

| ID | Assumption |
|---|---|
| AoU-01 | The M7 10 ms safety task shall be the highest-priority OS task (no preemption). |
| AoU-02 | Shared SRAM IPC region shall be mapped as non-cached in both A53 MMU and M7 MPU. |
| AoU-03 | HSE firmware >= v3.0.0 with CMAC-AES-128 key provisioned in slot 0x00000001. |
| AoU-04 | Hardware SWT timeout shall be set to ≥ 50 ms (WdgM services every 5 ms). |
| AoU-05 | The vehicle dynamics sensors shall provide data within ±2% accuracy. |
| AoU-06 | The integrator shall implement the OTA port, including the signature check of a new image with the key in HSE slot 0x00000002. The default port accepts no image. |
| AoU-07 | The integrator shall monitor the age of the AI command (DEM_EVENT_IPC_FRAME_TIMEOUT is reserved for this). The supervisor keeps the last valid command. |
| AoU-08 | The integrator shall supply an estimate of the available road friction with VD_SetRoadFriction() at least every 100 ms. Without it the supervisor uses the friction in use, which is a lower bound and restricts the steering more than necessary. |
| AoU-09 | VD_SetRawSensors() shall be called before the scheduler starts and in every 10 ms cycle. |

*The HARA of a vehicle programme supersedes this document.*
