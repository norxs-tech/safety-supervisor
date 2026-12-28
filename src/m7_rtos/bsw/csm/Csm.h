/**
 * =====================================================================================
 * @file        Csm.h
 * @brief       Crypto service manager: CMAC, AES-CBC and random numbers of the Hardware
 *              Security Engine (HSE) of the NXP S32G. The keys stay in the HSE.
 *
 *              The interface takes its names from the AUTOSAR module and is smaller: a
 *              key identifier in place of a job, and synchronous calls only.
 *
 *              Every call is bounded in time and fails closed. Only the success code of
 *              the HSE, received for this request, is reported as success.
 *
 *              The functions are not reentrant: one caller at a time.
 * @project     Autonomous Safety-Supervisor Gateway (SEooC)
 * @standards   ISO 26262-6 ASIL D, AUTOSAR R25-11 SWS_CryptoServiceManager,
 *              UN R155, FIPS 197, NIST SP 800-38A (CBC), NIST SP 800-38B (CMAC)
 * @author      norxs-lab
 * @copyright   (c) 2026 norxs Technology LLC. All rights reserved.
 *              Contact: contact@norxs.com | https://www.norxs.com/
 * @license     SPDX-License-Identifier: LicenseRef-norxs-RI-1.0
 * =====================================================================================
 */

#ifndef CSM_H
#define CSM_H

#include "Platform_Types.h"

/*=====================================================================================
 * Result codes of this module. The return values of AUTOSAR (SWS_Csm_91043) have other
 * numbers.
 *====================================================================================*/
typedef uint8 Crypto_ResultType;
#define CRYPTO_E_OK              ((Crypto_ResultType)0x00U) /**< Confirmed by the HSE   */
#define CRYPTO_E_BUSY            ((Crypto_ResultType)0x01U) /**< Earlier request is open */
#define CRYPTO_E_SMALL_BUFFER    ((Crypto_ResultType)0x02U) /**< Output buffer too small */
#define CRYPTO_E_ENTROPY_EXHAUSTED ((Crypto_ResultType)0x03U) /**< Generator not ready  */
#define CRYPTO_E_AUTH_FAILED     ((Crypto_ResultType)0x04U) /**< The MAC is wrong       */
#define CRYPTO_E_KEY_NOT_VALID   ((Crypto_ResultType)0x05U) /**< No key for this use    */
#define CRYPTO_E_TIMEOUT         ((Crypto_ResultType)0x06U) /**< No answer of the HSE   */
#define CRYPTO_E_PARAM           ((Crypto_ResultType)0x07U) /**< Pointer or length      */
#define CRYPTO_E_NOT_READY       ((Crypto_ResultType)0x08U) /**< Csm_Init() has failed  */
#define CRYPTO_E_REFUSED         ((Crypto_ResultType)0x09U) /**< Other answer of the HSE */

/*=====================================================================================
 * Key identifiers of the application. The port maps them to key handles of the HSE.
 *====================================================================================*/
typedef uint32 Csm_KeyIdType;
#define CSM_KEYID_IPC_MAC_KEY        (0x00000001UL) /**< CMAC key of the AI commands    */
#define CSM_KEYID_NVM_ENCRYPT_KEY    (0x00000002UL) /**< AES-256 key of the NvM blocks  */

/*=====================================================================================
 * Sizes and limits
 *====================================================================================*/
#define CSM_CMAC_AES128_TAG_BYTES    (16U)     /**< Complete CMAC                       */
#define CSM_CMAC_TRUNCATED_BYTES     (8U)      /**< Shortest CMAC that is used          */
#define CSM_AES_BLOCK_BYTES          (16U)     /**< Block and initialization vector     */
#define CSM_MAX_DATA_BYTES           (1472U)   /**< Payload of one UDP datagram         */
#define CSM_MAX_RANDOM_BYTES         (512U)    /**< Largest request of the HSE          */

/** Reads of the status register while waiting for the HSE. It bounds every call. The time
 *  depends on the clocks; it has to stay below the deadline of the calling task. */
#ifndef CSM_HSE_MAX_POLLS
#define CSM_HSE_MAX_POLLS            (10000UL)
#endif

/*=====================================================================================
 * API Declarations
 *====================================================================================*/

/**
 * @brief  Prepare the module: identifiers from the port, HSE firmware initialized,
 *         channel free. Without success every service returns CRYPTO_E_NOT_READY. Can be
 *         called again.
 * @return E_OK if the services can be used, else E_NOT_OK.
 */
extern Std_ReturnType Csm_Init(void);

/**
 * @brief  Generate an AES-CMAC.
 * @param  KeyId       [in]  CSM_KEYID_*.
 * @param  DataPtr     [in]  Input data.
 * @param  DataLength  [in]  1 to CSM_MAX_DATA_BYTES.
 * @param  MacPtr      [out] MAC. All zero if the request has failed.
 * @param  MacLength   [io]  In: size of the buffer, at least CSM_CMAC_TRUNCATED_BYTES.
 *                           Out: length of the MAC, 0 if the request has failed. A buffer
 *                           below 16 bytes receives the leading bytes of the MAC.
 * @return CRYPTO_E_OK or the reason of the failure. With CRYPTO_E_PARAM and
 *         CRYPTO_E_SMALL_BUFFER nothing is written.
 */
extern Crypto_ResultType Csm_MacGenerate(
    Csm_KeyIdType   KeyId,
    const uint8   * const DataPtr,
    uint32          DataLength,
    uint8         * const MacPtr,
    uint32        * const MacLength);

/**
 * @brief  Verify an AES-CMAC inside the HSE.
 * @param  KeyId       [in]  CSM_KEYID_*.
 * @param  DataPtr     [in]  Data that the MAC protects.
 * @param  DataLength  [in]  1 to CSM_MAX_DATA_BYTES.
 * @param  MacPtr      [in]  Received MAC.
 * @param  MacLength   [in]  CSM_CMAC_TRUNCATED_BYTES to CSM_CMAC_AES128_TAG_BYTES.
 * @return CRYPTO_E_OK only if the HSE has confirmed the MAC, CRYPTO_E_AUTH_FAILED if it
 *         is wrong, else the reason why it was not checked.
 */
extern Crypto_ResultType Csm_MacVerify(
    Csm_KeyIdType   KeyId,
    const uint8   * const DataPtr,
    uint32          DataLength,
    const uint8   * const MacPtr,
    uint32          MacLength);

/**
 * @brief  Encrypt with AES in CBC mode. The key in the HSE has to be an AES-256 key.
 * @param  KeyId       [in]  CSM_KEYID_*.
 * @param  IV          [in]  Initialization vector, 16 bytes, not predictable.
 * @param  PlainText   [in]  Input.
 * @param  PlainLen    [in]  Multiple of 16, up to CSM_MAX_DATA_BYTES.
 * @param  CipherText  [out] Output of the same length, written on success only. May be
 *                           the buffer of the input.
 * @return CRYPTO_E_OK or the reason of the failure.
 */
extern Crypto_ResultType Csm_AES256_Encrypt(
    Csm_KeyIdType   KeyId,
    const uint8   * const IV,
    const uint8   * const PlainText,
    uint32          PlainLen,
    uint8         * const CipherText);

/**
 * @brief  Random numbers of the HSE.
 * @param  Buffer   [out] Output, written on success only.
 * @param  Length   [in]  1 to CSM_MAX_RANDOM_BYTES.
 * @return CRYPTO_E_OK, CRYPTO_E_ENTROPY_EXHAUSTED while the generator of the HSE is not
 *         initialized, else the reason of the failure.
 */
extern Crypto_ResultType Csm_GenerateRandom(
    uint8  * const Buffer,
    uint32          Length);

#endif /* CSM_H */
