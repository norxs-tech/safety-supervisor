/**
 * =====================================================================================
 * @file        E2E.h
 * @brief       AUTOSAR R25-11 End-to-End Protection Library — Profile 5 & Profile 22
 *              Profile 5:  CRC-16 (poly 0x1021), 8-bit counter, 16-bit implicit Data ID.
 *              Profile 22: CRC-8H2F (poly 0x2F), 4-bit counter, Data ID list.
 *              Detects: corruption, loss, repetition, wrong sequence, masquerading.
 *              Layouts and CRC order follow AUTOSAR PRS_E2EProtocol; the example
 *              vectors of that specification are part of the unit tests.
 * @project     Autonomous Safety-Supervisor Gateway (SEooC)
 * @standards   ISO 26262-6 ASIL-D, AUTOSAR R25-11 SWS_E2ELibrary, IEC 61508
 * @author      norxs-lab
 * @copyright   (c) 2026 norxs Technology LLC. All rights reserved.
 *              Contact: contact@norxs.com | https://www.norxs.com/
 * @license     SPDX-License-Identifier: LicenseRef-norxs-RI-1.0
 * @history
 * Version      Date        Author          Modification
 * 0.9.0-RC1    2026-06-01  norxs-lab       V3.0 AUTOSAR R25-11 Refactoring
 * 0.10.0       2026-12-22  norxs-lab       Wire format of both profiles per PRS_E2EProtocol
 * =====================================================================================
 */

#ifndef E2E_H
#define E2E_H

#include "Platform_Types.h"

/*=====================================================================================
 * E2E Status / Error Codes
 *====================================================================================*/
typedef uint8 E2E_PCheckStatusType;
#define E2E_P_STATUS_OK            ((E2E_PCheckStatusType)0x00U) /**< New data, counter +1     */
#define E2E_P_STATUS_REPEATED      ((E2E_PCheckStatusType)0x01U) /**< Counter repeated         */
#define E2E_P_STATUS_WRONGSEQUENCE ((E2E_PCheckStatusType)0x02U) /**< Counter jump too large   */
#define E2E_P_STATUS_ERROR         ((E2E_PCheckStatusType)0x03U) /**< CRC or parameter error   */
#define E2E_P_STATUS_OKSOMELOST    ((E2E_PCheckStatusType)0x04U) /**< New data, some lost      */

/*=====================================================================================
 * E2E Profile 5 Configuration
 *  Used for: IPC frames between the cores (up to 4096 bytes)
 *  Header (3 bytes at Offset): CRC low byte, CRC high byte, counter
 *====================================================================================*/
#define E2E_P5_MAX_DELTA_COUNTER    (1U)      /**< Default: no frame may be missing      */
#define E2E_P5_HEADER_BYTES         (3U)      /**< CRC (2) + counter (1)                 */
#define E2E_P5_CRC_BYTES            (2U)
#define E2E_P5_MAX_DATA_BYTES       (4096U)   /**< Longest protected data                */
#define E2E_P5_COUNTER_INIT_CHECK   (0xFFU)   /**< Receiver start value: first frame is 0 */

typedef struct
{
    uint16 Offset;              /**< Bit offset of the E2E header, multiple of 8          */
    uint16 DataLength;          /**< Length of the protected data in bits, multiple of 8  */
    uint16 DataID;              /**< Identifier of the data, part of the CRC, not sent    */
    uint8  MaxDeltaCounter;     /**< Largest accepted counter step                        */
} E2E_P5ConfigType;

typedef struct
{
    uint8 Counter;              /**< Counter of the last frame with a correct CRC         */
} E2E_P5CheckStateType;

typedef struct
{
    uint8 Counter;              /**< Counter of the next frame (0..255, wraps)            */
} E2E_P5ProtectStateType;

/*=====================================================================================
 * E2E Profile 22 Configuration
 *  Used for: short frames of fixed length, for example CAN FD chassis frames
 *  Header (at Offset): byte 0 CRC-8H2F, byte 1 low nibble counter.
 *  The high nibble of byte 1 belongs to the user data and is covered by the CRC.
 *====================================================================================*/
#define E2E_P22_MAX_DELTA_COUNTER   (1U)
#define E2E_P22_HEADER_BYTES        (2U)
#define E2E_P22_COUNTER_MASK        (0x0FU)   /**< 4-bit counter                          */
#define E2E_P22_COUNTER_INIT_CHECK  (0x00U)   /**< Sender increments first: first frame is 1 */

typedef struct
{
    uint8  DataIDList[16];      /**< Data ID per counter value, appended to the CRC input */
    uint16 Offset;              /**< Bit offset of the E2E header, multiple of 8          */
    uint16 DataLength;          /**< Length of the protected data in bits, multiple of 8  */
    uint8  MaxDeltaCounter;     /**< Largest accepted counter step                        */
} E2E_P22ConfigType;

typedef struct
{
    uint8 Counter;              /**< Counter of the last frame with a correct CRC         */
} E2E_P22CheckStateType;

typedef struct
{
    uint8 Counter;              /**< Counter of the last frame sent                       */
} E2E_P22ProtectStateType;

/*=====================================================================================
 * API Declarations
 *====================================================================================*/

/** @brief Set the sender state of Profile 5 to its start value. */
extern Std_ReturnType E2E_P5ProtectInit(E2E_P5ProtectStateType * const State);

/** @brief Set the receiver state of Profile 5 to its start value. */
extern Std_ReturnType E2E_P5CheckInit(E2E_P5CheckStateType * const State);

/**
 * @brief  Protect a frame with E2E Profile 5.
 * @param  Config   [in]  Profile 5 configuration.
 * @param  State    [io]  Sender state; the counter advances on success.
 * @param  Data     [io]  Complete frame; the header at Config->Offset is written.
 * @param  Length   [in]  Length of the frame in bytes, must equal DataLength / 8.
 * @return E_OK on success, E_NOT_OK on invalid parameters (frame unchanged).
 */
extern Std_ReturnType E2E_P5Protect(
    const E2E_P5ConfigType    * const Config,
    E2E_P5ProtectStateType    * const State,
    uint8                     * const Data,
    uint16                            Length);

/**
 * @brief  Check a received frame with E2E Profile 5.
 * @param  Config   [in]  Profile 5 configuration.
 * @param  State    [io]  Receiver state; follows the counter of every frame whose CRC is
 *                        correct, so that the receiver re-synchronises after a gap.
 * @param  Data     [in]  Received frame.
 * @param  Length   [in]  Length of the frame in bytes.
 * @param  Status   [out] Result. Use the data only on OK or OKSOMELOST.
 * @return E_OK when the check ran, E_NOT_OK on invalid parameters.
 */
extern Std_ReturnType E2E_P5Check(
    const E2E_P5ConfigType    * const Config,
    E2E_P5CheckStateType      * const State,
    const uint8               * const Data,
    uint16                            Length,
    E2E_PCheckStatusType      * const Status);

/** @brief Set the sender state of Profile 22 to its start value. */
extern Std_ReturnType E2E_P22ProtectInit(E2E_P22ProtectStateType * const State);

/** @brief Set the receiver state of Profile 22 to its start value. */
extern Std_ReturnType E2E_P22CheckInit(E2E_P22CheckStateType * const State);

/**
 * @brief  Protect a frame with E2E Profile 22. Parameters as for E2E_P5Protect.
 *         The CRC covers the complete frame except the CRC byte itself.
 */
extern Std_ReturnType E2E_P22Protect(
    const E2E_P22ConfigType   * const Config,
    E2E_P22ProtectStateType   * const State,
    uint8                     * const Data,
    uint16                            Length);

/** @brief Check a received frame with E2E Profile 22. Parameters as for E2E_P5Check. */
extern Std_ReturnType E2E_P22Check(
    const E2E_P22ConfigType   * const Config,
    E2E_P22CheckStateType     * const State,
    const uint8               * const Data,
    uint16                            Length,
    E2E_PCheckStatusType      * const Status);

/**
 * @brief  CRC-16 (poly 0x1021, no reflection, no final XOR), as used by Profile 5.
 * @param  Data       [in]  Input data.
 * @param  Length     [in]  Length in bytes.
 * @param  StartValue [in]  0xFFFF for the first block, else the CRC of the previous block.
 * @return 16-bit CRC, 0x0000 when Data is NULL.
 */
extern uint16 E2E_CRC16_CCITT(
    const uint8 * const Data,
    uint16              Length,
    uint16              StartValue);

/**
 * @brief  CRC-8H2F (poly 0x2F, final XOR 0xFF), as used by Profile 22.
 * @param  Data       [in]  Input data.
 * @param  Length     [in]  Length in bytes.
 * @param  StartValue [in]  0xFF for the first block, else the CRC of the previous block.
 * @param  IsFirst    [in]  TRUE for the first block, FALSE to continue.
 * @return 8-bit CRC, 0x00 when Data is NULL.
 */
extern uint8 E2E_CRC8_H2F(
    const uint8 * const Data,
    uint16              Length,
    uint8               StartValue,
    boolean             IsFirst);

#endif /* E2E_H */
