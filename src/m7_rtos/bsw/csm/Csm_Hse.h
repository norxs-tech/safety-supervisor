/**
 * =====================================================================================
 * @file        Csm_Hse.h
 * @brief       Interface between the crypto service manager and the HSE: message unit,
 *              service descriptors, shared memory, and the port of the integrator. Only
 *              for Csm.c, Csm_Port.c and the tests.
 *
 *              Register offsets, status bits, identifiers and response codes as published
 *              in the NXP Linux driver drivers/crypto/hse, files hse-mu.c and hse-abi.h:
 *                1. The service descriptor is written to memory shared with the HSE.
 *                2. Its bus address is written to the transmit register of one channel of
 *                   the message unit (MU).
 *                3. The HSE sets the receive flag of the channel and returns one code.
 * @project     Autonomous Safety-Supervisor Gateway (SEooC)
 * @standards   ISO 26262-6 ASIL D, AUTOSAR R25-11 SWS_CryptoServiceManager
 * @author      norxs-lab
 * @copyright   (c) 2026 norxs Technology LLC. All rights reserved.
 *              Contact: contact@norxs.com | https://www.norxs.com/
 * @license     SPDX-License-Identifier: LicenseRef-norxs-RI-1.0
 * =====================================================================================
 */

#ifndef CSM_HSE_H
#define CSM_HSE_H

#include <stdint.h>   /* uintptr_t: bus address of the shared memory */
#include "Platform_Types.h"
#include "Csm.h"

/*=====================================================================================
 * Message unit: registers seen by the host
 *====================================================================================*/

/** MU 1. The channel must belong to this driver alone. The gateway for the Cortex-A53 in the
 *  companion repository uses MU 0. */
#ifndef CSM_HSE_MU_BASE_ADDR
#define CSM_HSE_MU_BASE_ADDR          (0x40211000UL)
#endif
#define CSM_HSE_CHANNEL               (1U)       /**< Channel 0 is administrative       */
#define CSM_HSE_CHANNEL_BIT           (0x00000002U)

#define HSE_MU_FSR_OFFSET             (0x104U)   /**< Bits 0-15 busy, 16-31 HSE status  */
#define HSE_MU_TSR_OFFSET             (0x124U)   /**< 1: transmit register is empty     */
#define HSE_MU_RSR_OFFSET             (0x12CU)   /**< 1: response is pending            */
#define HSE_MU_TR_OFFSET              (0x200U + (4U * CSM_HSE_CHANNEL))
#define HSE_MU_RR_OFFSET              (0x280U + (4U * CSM_HSE_CHANNEL))

#define HSE_STATUS_RNG_INIT_OK        (0x00200000U) /**< Random numbers available       */
#define HSE_STATUS_INIT_OK            (0x01000000U) /**< HSE firmware initialized       */

/*=====================================================================================
 * Service identifiers and response codes
 *====================================================================================*/
#define HSE_SRV_ID_MAC                (0x00A50201U)
#define HSE_SRV_ID_SYM_CIPHER         (0x00A50203U)
#define HSE_SRV_ID_GET_RANDOM_NUM     (0x00000300U)

#define HSE_SRV_RSP_OK                (0x55A5AA33U)
#define HSE_SRV_RSP_VERIFY_FAILED     (0x55A5A164U)
#define HSE_SRV_RSP_KEY_NOT_AVAILABLE (0xA5AA51B2U)
#define HSE_SRV_RSP_KEY_INVALID       (0xA5AA52B4U)
#define HSE_SRV_RSP_KEY_EMPTY         (0xA5AA5317U)

/*=====================================================================================
 * Service descriptor: offsets in bytes, little endian. All other bytes are zero, which
 * selects the one-pass mode and buffers without a scatter list.
 *====================================================================================*/
#define HSE_DESC_BYTES                (256U)     /**< Longest descriptor                */
#define HSE_DESC_SERVICE_ID           (0U)

#define HSE_MAC_DIRECTION             (10U)
#define HSE_MAC_ALGORITHM             (12U)
#define HSE_MAC_CIPHER                (16U)      /**< Published for the hash of an HMAC */
#define HSE_MAC_KEY_HANDLE            (28U)
#define HSE_MAC_INPUT_LENGTH          (32U)
#define HSE_MAC_INPUT_ADDR            (36U)      /**< 64 bit                            */
#define HSE_MAC_TAG_LENGTH_ADDR       (44U)      /**< 64 bit                            */
#define HSE_MAC_TAG_ADDR              (52U)      /**< 64 bit                            */

#define HSE_CIPHER_ALGORITHM          (10U)
#define HSE_CIPHER_BLOCK_MODE         (11U)
#define HSE_CIPHER_DIRECTION          (12U)
#define HSE_CIPHER_KEY_HANDLE         (16U)
#define HSE_CIPHER_IV_ADDR            (20U)      /**< 64 bit                            */
#define HSE_CIPHER_INPUT_LENGTH       (28U)
#define HSE_CIPHER_INPUT_ADDR         (32U)      /**< 64 bit                            */
#define HSE_CIPHER_OUTPUT_ADDR        (40U)      /**< 64 bit                            */

#define HSE_RNG_CLASS                 (8U)
#define HSE_RNG_LENGTH                (12U)
#define HSE_RNG_ADDR                  (16U)      /**< 64 bit                            */

/* Values of the fields */
#define HSE_ALGORITHM_AES             (0x10U)
#define HSE_BLOCK_MODE_CBC            (2U)
#define HSE_DIRECTION_ENCRYPT         (1U)
#define HSE_DIRECTION_GENERATE        (1U)
#define HSE_RNG_CLASS_PTG3            (2U)       /**< With prediction resistance        */
#define HSE_MIN_RANDOM_BYTES          (32U)      /**< Smallest request of the HSE       */

/** Key handle: catalog << 16 | group << 8 | slot. Catalog 0 holds keys of NXP. */
#define HSE_KEY_HANDLE_INVALID        (0xFFFFFFFFU)
#define HSE_KEY_CATALOG(handle)       ((handle) >> 16U)

/*=====================================================================================
 * Memory shared with the HSE. Input and output go through it: the HSE never receives an
 * address of the caller.
 *====================================================================================*/
typedef struct
{
    uint8  Descriptor[HSE_DESC_BYTES];           /**< First member: its address is sent */
    uint8  Input[CSM_MAX_DATA_BYTES];
    uint8  Output[CSM_MAX_DATA_BYTES];           /**< MAC, ciphertext or random numbers */
    uint8  Iv[CSM_AES_BLOCK_BYTES];
    uint32 TagLength;                            /**< In: size, out: length of the MAC  */
} Csm_HseSharedMemoryType;

extern volatile Csm_HseSharedMemoryType Csm_HseShared;

/*=====================================================================================
 * Port: implemented by the integrator for the device (Csm_Port.c)
 *====================================================================================*/

/** Values of the HSE firmware interface that NXP publishes only with the firmware. */
typedef struct
{
    uint8 MacAlgorithmCmac;                      /**< MAC algorithm: CMAC               */
    uint8 DirectionVerify;                       /**< Direction of the MAC service      */
} Csm_HseFirmwareIdsType;

/** @brief Identifiers from the header files of the installed HSE firmware.
 *  @return E_OK only if both values have been set. */
extern Std_ReturnType Csm_Port_GetFirmwareIds(Csm_HseFirmwareIdsType * const Ids);

/** @brief Key handle of the HSE for a key identifier of the application.
 *  @return E_OK only if the key has been installed for this use. */
extern Std_ReturnType Csm_Port_GetKeyHandle(Csm_KeyIdType KeyId, uint32 * const KeyHandle);

/*=====================================================================================
 * Access to the message unit. The unit tests put a model of the HSE in its place.
 *====================================================================================*/
#ifdef UNIT_TEST_BUILD
extern uint32 SimHse_ReadRegister(uint32 Offset);
extern void SimHse_WriteRegister(uint32 Offset, uint32 Value);
#define CSM_HSE_SHARED_BUS_ADDR       (0x34158000U)
#define HSE_MU_READ(offset)           SimHse_ReadRegister(offset)
#define HSE_MU_WRITE(offset, value)   SimHse_WriteRegister((offset), (value))
#define HSE_MEMORY_BARRIER()          __asm volatile ("" ::: "memory")
#else
#define CSM_HSE_SHARED_BUS_ADDR       ((uint32)(uintptr_t)&Csm_HseShared)
#define HSE_MU_READ(offset)           (*((volatile uint32 *)(CSM_HSE_MU_BASE_ADDR + (offset))))
#define HSE_MU_WRITE(offset, value)   (*((volatile uint32 *)(CSM_HSE_MU_BASE_ADDR + (offset))) = (value))
#define HSE_MEMORY_BARRIER()          __asm volatile ("dsb 0xF" ::: "memory")
#endif

#endif /* CSM_HSE_H */
