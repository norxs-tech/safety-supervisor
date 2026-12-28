/**
 * =====================================================================================
 * @file        sim_hse.h
 * @brief       Model of the Hardware Security Engine (HSE) of the NXP S32G for the unit
 *              tests: one channel of a message unit, the service descriptors, and the port
 *              of the crypto service manager.
 *
 *              Registers and descriptors follow the NXP Linux driver (drivers/crypto/hse,
 *              files hse-mu.c and hse-abi.h). They are written here a second time and not
 *              taken from Csm_Hse.h, so a wrong offset in the driver is noticed.
 *
 *              The model calculates no CMAC and no AES. Its results depend on the key,
 *              the length and every byte of the input, which is enough to show what has
 *              reached the HSE.
 * @project     Autonomous Safety-Supervisor Gateway (SEooC)
 * @standards   ISO 26262-6 (unit verification)
 * @author      norxs-lab
 * @copyright   (c) 2026 norxs Technology LLC. All rights reserved.
 *              Contact: contact@norxs.com | https://www.norxs.com/
 * @license     SPDX-License-Identifier: LicenseRef-norxs-RI-1.0
 * =====================================================================================
 */

#ifndef SIM_HSE_H
#define SIM_HSE_H

#include "Platform_Types.h"

#define SIM_HSE_TAG_BYTES       (16U)
#define SIM_HSE_KEY_HANDLE      (0x00020103U)   /**< RAM catalog, group 1, slot 3       */

typedef struct
{
    /* Behavior, set by the tests */
    boolean InitOk;             /**< The firmware is initialized                        */
    boolean RngOk;              /**< The random number generator is initialized         */
    boolean Silent;             /**< No answer until SimHse_AnswerNow()                 */
    boolean Busy;               /**< Channel is busy                                    */
    boolean Full;               /**< Transmit register is not empty                     */
    boolean Stuck;              /**< The receive flag stays set after reading           */
    boolean Lost;               /**< Shows a free channel although a request is open    */
    uint32  Delay;              /**< Reads of the receive flag before the answer        */
    boolean Force;              /**< ForcedResponse in place of the calculated one      */
    uint32  ForcedResponse;
    uint32  ReturnedTagLength;  /**< Written to the tag length after "generate"         */

    /* Port of the integrator */
    Std_ReturnType PortFirmwareIds;
    uint8          PortVerify;  /**< Value for "verify"; the HSE has its own            */
    Std_ReturnType PortKey;
    uint32         PortKeyHandle;

    /* Observations */
    uint32  Requests;           /**< Descriptors received                               */
    uint32  Reads;              /**< Register reads                                     */
    uint32  Errors;             /**< Wrong register, address, length or reserved field,
                                 *   or an answer that was read before it had come      */
    uint32  RandomLength;       /**< Length of the last request for random numbers      */

    /* Internal */
    boolean Open;               /**< Request received, answer not sent                  */
    boolean Pending;            /**< Answer not read                                    */
    uint32  Response;
} SimHse_StateType;

extern SimHse_StateType SimHse;

/** @brief Engine and port work, nothing is open. */
extern void SimHse_Start(void);

/** @brief Send the answer to the open request now. */
extern void SimHse_AnswerNow(void);

/** @brief Tag that the model calculates with its key. */
extern void SimHse_Tag(const uint8 *Data, uint32 Length, uint8 Tag[SIM_HSE_TAG_BYTES]);

/** @brief Ciphertext that the model calculates with its key. */
extern void SimHse_Cipher(const uint8 *Iv, const uint8 *Input, uint32 Length, uint8 *Output);

/** @brief Byte of the random numbers. */
extern uint8 SimHse_Random(uint32 Index);

#endif /* SIM_HSE_H */
