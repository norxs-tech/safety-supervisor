/**
 * =====================================================================================
 * @file        test_support.h
 * @brief       Check macro, test groups, and functions that several of them use: start of
 *              the device, time in steps of one millisecond, and cycles of the
 *              safety chain.
 * @project     Autonomous Safety-Supervisor Gateway (SEooC)
 * @standards   ISO 26262-6 (unit verification)
 * @author      norxs-lab
 * @copyright   (c) 2026 norxs Technology LLC. All rights reserved.
 *              Contact: contact@norxs.com | https://www.norxs.com/
 * @license     SPDX-License-Identifier: LicenseRef-norxs-RI-1.0
 * =====================================================================================
 */

#ifndef TEST_SUPPORT_H
#define TEST_SUPPORT_H

#include <stdio.h>
#include "Dem.h"
#include "Rte_Type.h"

#define PASS 0
#define FAIL 1

#define CHECK(cond, msg)                                          \
    do {                                                          \
        if (!(cond)) { printf("FAIL: %s\n", (msg)); return FAIL; }\
    } while (0)

/*=====================================================================================
 * Test groups. Each one returns PASS or FAIL
 *====================================================================================*/
extern int test_crc_kat(void);          /* test_e2e.c */
extern int test_e2e_p5(void);
extern int test_e2e_p22(void);
extern int test_e2e_null(void);
extern int test_ipc(void);              /* test_ipc.c */
extern int test_safe_data(void);        /* test_rte.c */
extern int test_rte(void);
extern int test_wdgm(void);             /* test_wdgm.c */
extern int test_dem(void);              /* test_dem.c */
extern int test_sbst(void);             /* test_sbst.c */
extern int test_dynamics(void);         /* test_dynamics.c */
extern int test_arbitrator(void);       /* test_arbitrator.c */
extern int test_safe_state(void);       /* test_safe_state.c */
extern int test_scheduler(void);        /* test_scheduler.c */
extern int test_chain(void);            /* test_chain.c */
extern int test_ota(void);              /* test_ota.c */
extern int test_idps(void);             /* test_idps.c */
extern int test_csm(void);              /* test_csm.c */

/** @brief Write the curves of the README to two files in the folder (test_safe_state.c). */
extern int write_traces(const char *Folder);

/*=====================================================================================
 * Private variables of the scheduler (Os.c)
 *====================================================================================*/
#define TASKS       (3U)        /**< Safety chain, watchdog manager, diagnostics         */

extern volatile uint32 Os_TickMs;
extern volatile uint32 Os_TickMs_Inverse;
extern volatile uint32 Os_Release[TASKS];
extern volatile uint32 Os_Release_Inverse[TASKS];
extern uint32          Os_SuspendDepth;
extern uint32          Os_SavedPrimask;

/*=====================================================================================
 * Device with the safety chain, in the models of sim_*.c
 *====================================================================================*/

/** @brief State after the reset of the device: hardware without a fault, and the variables of
 *         the scheduler are zero. The vehicle drives straight on. */
extern void reset_device(float32 Speed_mps);

/** @brief reset_device() and Os_Start(). */
extern Std_ReturnType start_device(float32 Speed_mps);

/** @brief One millisecond: hardware watchdog, timer interrupt, and the tasks that are due. */
extern void run_millisecond(void);

/** @brief Ten milliseconds: one run of the safety chain, two of the watchdog manager. */
extern void run_cycle(void);

/** @brief Number of runnables in a cycle. */
#define RUNNABLES   (6U)

/** @brief One cycle of the components without the scheduler. The function Fault is called
 *         before the runnable with the number Position: 0 inputs of the vehicle,
 *         1 IpcHandler, 2 VehicleDynamics, 3 SafetyArbitrator, 4 SafeStateMgr, 5 output to
 *         the actuators, RUNNABLES: not called. */
extern void run_components(uint32 Position, void (*Fault)(void));

/** @brief Write a command to the port of the arbitrator. */
extern void send_command(float32 Steer_deg, float32 Accel_mps2, float32 YawRate_radps);

/** @brief send_command() and run_cycle(). Returns the result of the arbitrator. The command
 *         to the actuators is in SimVehicle.Command. */
extern ArbitrationResultType run_command(float32 Steer_deg, float32 Accel_mps2, float32 YawRate_radps);

/** @brief start_device() and a first cycle that releases the safe state. Without a friction
 *         estimate (0) the envelope is the one of black ice. */
extern void start_driving(float32 Speed_mps, float32 RoadFriction);

/** @brief Last result of the arbitrator. */
extern ArbitrationResultType last_result(void);

/** @brief Steering angle of the controlled stop: from Start_deg back to zero in 50 cycles with
 *         3t² - 2t³. Cycle 0 is the first one of the safe state. */
extern double stop_angle_deg(float32 Start_deg, uint32 Cycle);

/** @brief TRUE if both values have the same bits, so that nothing has changed on the way. */
extern boolean is_same(float32 Actual, float32 Expected);

/** @brief TRUE if the last command to the actuators belongs to the controlled stop: the angle
 *         above, and a deceleration from 2.0 to 3.5 m/s² in the same time. */
extern boolean stop_command_is(float32 Start_deg, uint32 Cycle);

/** @brief TRUE if the last command to the actuators holds the brake at standstill. */
extern boolean brake_is_held(void);

/** @brief TRUE if the last report of an event was a failure. */
extern boolean event_failed(Dem_EventIdType EventId);

/** @brief Report an event as passed, so that the next failure can be seen. */
extern void clear_event(Dem_EventIdType EventId);

#endif /* TEST_SUPPORT_H */
