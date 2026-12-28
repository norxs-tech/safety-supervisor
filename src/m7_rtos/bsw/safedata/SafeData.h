/**
 * =====================================================================================
 * @file        SafeData.h
 * @brief       Variables that are stored twice: the value and its bitwise inverse.
 *
 *              A flipped bit in one of the two copies shows when the variable is loaded.
 *              The state of the safety components, the buffers of the RTE, the state of the
 *              watchdog manager and the time of the scheduler are stored in this way. A
 *              component loads its state at the start of a runnable, works on the local copy
 *              and stores it at the end.
 *
 *              Memory that holds zeros in both copies has never been stored. It is refused
 *              like a flipped bit, so no component can run without its initialization.
 * @project     Autonomous Safety-Supervisor Gateway (SEooC)
 * @standards   ISO 26262-6 ASIL D
 * @author      norxs-lab
 * @copyright   (c) 2026 norxs Technology LLC. All rights reserved.
 *              Contact: contact@norxs.com | https://www.norxs.com/
 * @license     SPDX-License-Identifier: LicenseRef-norxs-RI-1.0
 * =====================================================================================
 */

#ifndef SAFE_DATA_H
#define SAFE_DATA_H

#include "Platform_Types.h"

/**
 * @brief  Store a value and its inverse.
 * @param  Value    [out] First copy.
 * @param  Inverse  [out] Second copy, every bit inverted.
 * @param  Source   [in]  New value.
 * @param  Bytes    [in]  Size of the variable, the same for all three.
 * @req    SSR-PLT-001
 */
extern void SafeData_Store(volatile uint8 * const Value, volatile uint8 * const Inverse,
                           const uint8 * const Source, uint32 Bytes);

/**
 * @brief  Load a value if both copies agree.
 * @param  Target   [out] The value, or zeros if the copies do not agree.
 * @param  Value    [in]  First copy.
 * @param  Inverse  [in]  Second copy.
 * @param  Bytes    [in]  Size of the variable, the same for all three.
 * @return TRUE, or FALSE for a flipped bit and for a variable that was never stored.
 * @req    SSR-PLT-001
 */
extern boolean SafeData_Load(uint8 * const Target, const volatile uint8 * const Value,
                             const volatile uint8 * const Inverse, uint32 Bytes);

#endif /* SAFE_DATA_H */
