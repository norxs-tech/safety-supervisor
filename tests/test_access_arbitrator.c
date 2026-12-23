/**
 * =====================================================================================
 * @file        test_access_arbitrator.c
 * @brief       Gives the unit tests access to the private safe-state flag of the safety
 *              arbitrator. The test program compiles this file instead of
 *              SwcSafetyArbitrator.c, which it contains unchanged.
 * @project     Autonomous Safety-Supervisor Gateway (SEooC)
 * @standards   ISO 26262-6 (fault injection)
 * @author      norxs-lab
 * @copyright   (c) 2026 norxs Technology LLC. All rights reserved.
 *              Contact: contact@norxs.com | https://www.norxs.com/
 * @license     SPDX-License-Identifier: LicenseRef-norxs-RI-1.0
 * @history
 * Version      Date        Author          Modification
 * 0.11.2       2026-12-24  norxs-lab       First version
 * =====================================================================================
 */
#include "../src/m7_rtos/swc/swc_safety_arbitrator/SwcSafetyArbitrator.c"

void Test_FlipSafeStateInverse(uint32 Mask);

/** @brief Invert the bits of Mask in the inverse copy of the safe-state flag. */
void Test_FlipSafeStateInverse(uint32 Mask)
{
    SA_SafeStateActive_inv ^= Mask;
}
