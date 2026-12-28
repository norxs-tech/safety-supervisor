/**
 * =====================================================================================
 * @file        Csm.c
 * @brief       Crypto service manager: requests to the HSE of the NXP S32G over one
 *              channel of a message unit, with a bounded wait.
 *
 *              A request that has timed out stays open in the HSE. Its answer can arrive
 *              later and must not be taken for the answer to the next request, otherwise
 *              a wrong MAC could be accepted. Until the late answer has been read and
 *              discarded, every call returns CRYPTO_E_BUSY and leaves the shared memory
 *              unchanged.
 * @project     Autonomous Safety-Supervisor Gateway (SEooC)
 * @standards   ISO 26262-6 ASIL D, AUTOSAR R25-11 SWS_CryptoServiceManager
 * @author      norxs-lab
 * @copyright   (c) 2026 norxs Technology LLC. All rights reserved.
 *              Contact: contact@norxs.com | https://www.norxs.com/
 * @license     SPDX-License-Identifier: LicenseRef-norxs-RI-1.0
 * =====================================================================================
 */

#include <stddef.h>    /* offsetof */
#include "Csm.h"
#include "Csm_Hse.h"
#include "Dem.h"

/*=====================================================================================
 * Memory shared with the HSE, in a region of its own (tools/s32g_m7_safety.ld)
 *====================================================================================*/
volatile Csm_HseSharedMemoryType Csm_HseShared HSE_SRAM_ATTR __attribute__((aligned(64)));

#define SHARED_ADDR(member) \
    (CSM_HSE_SHARED_BUS_ADDR + (uint32)offsetof(Csm_HseSharedMemoryType, member))

/*=====================================================================================
 * Module Variables
 *====================================================================================*/
static boolean                Csm_Ready;
static boolean                Csm_RequestOpen;   /**< Sent, and no answer read so far   */
static Csm_HseFirmwareIdsType Csm_FirmwareIds;

/*=====================================================================================
 * Internal: shared memory
 *====================================================================================*/
#define CSM_START_SEC_CODE
#include "MemMap.h"

static void Csm_Put32(uint32 Offset, uint32 Value)
{
    uint32 i;

    for (i = 0U; i < 4U; i++)
    {
        Csm_HseShared.Descriptor[Offset + i] = (uint8)((Value >> (8U * i)) & 0xFFU);
    }
}

/* Addresses are 64 bits wide in the descriptor. The upper half stays zero: the shared memory
 * is below 4 GiB. */
static void Csm_PutAddress(uint32 Offset, uint32 Address)
{
    Csm_Put32(Offset, Address);
}

static void Csm_CopyIn(volatile uint8 * const Destination, const uint8 * const Source,
                       uint32 Length)
{
    uint32 i;

    for (i = 0U; i < Length; i++)
    {
        Destination[i] = Source[i];
    }
}

static void Csm_CopyOut(uint8 * const Destination, const volatile uint8 * const Source,
                        uint32 Length)
{
    uint32 i;

    for (i = 0U; i < Length; i++)
    {
        Destination[i] = Source[i];
    }
}

static void Csm_Clear(volatile uint8 * const Destination, uint32 Length)
{
    uint32 i;

    for (i = 0U; i < Length; i++)
    {
        Destination[i] = 0U;
    }
}

/*=====================================================================================
 * Internal: channel
 *====================================================================================*/

/* TRUE if the channel is free. The shared memory may be changed only then. */
static boolean Csm_AcquireChannel(void)
{
    boolean available = FALSE;
    uint32  busy;
    uint32  empty;
    uint32  pending;

    if ((HSE_MU_READ(HSE_MU_RSR_OFFSET) & CSM_HSE_CHANNEL_BIT) != 0U)
    {
        /* Late answer to a request that had timed out: read it, do not use it */
        (void)HSE_MU_READ(HSE_MU_RR_OFFSET);
        Csm_RequestOpen = FALSE;
    }

    busy    = HSE_MU_READ(HSE_MU_FSR_OFFSET) & CSM_HSE_CHANNEL_BIT;
    empty   = HSE_MU_READ(HSE_MU_TSR_OFFSET) & CSM_HSE_CHANNEL_BIT;
    pending = HSE_MU_READ(HSE_MU_RSR_OFFSET) & CSM_HSE_CHANNEL_BIT;

    if ((Csm_RequestOpen == FALSE) && (busy == 0U) && (empty != 0U) && (pending == 0U))
    {
        available = TRUE;
        Csm_Clear(Csm_HseShared.Descriptor, HSE_DESC_BYTES);
    }

    return available;
}

static Crypto_ResultType Csm_ResultFromResponse(uint32 Response)
{
    Crypto_ResultType retVal;

    switch (Response)
    {
        case HSE_SRV_RSP_OK:
            retVal = CRYPTO_E_OK;
            break;
        case HSE_SRV_RSP_VERIFY_FAILED:
            retVal = CRYPTO_E_AUTH_FAILED;
            break;
        case HSE_SRV_RSP_KEY_NOT_AVAILABLE:
        case HSE_SRV_RSP_KEY_INVALID:
        case HSE_SRV_RSP_KEY_EMPTY:
            retVal = CRYPTO_E_KEY_NOT_VALID;
            break;
        default:
            retVal = CRYPTO_E_REFUSED;
            break;
    }

    return retVal;
}

/* Send the descriptor and wait for the answer to it. */
static Crypto_ResultType Csm_Execute(void)
{
    Crypto_ResultType retVal  = CRYPTO_E_TIMEOUT;
    uint32            pending = 0U;
    uint32            polls   = CSM_HSE_MAX_POLLS;

    /* Descriptor and input have to be in memory before the HSE is notified */
    HSE_MEMORY_BARRIER();
    Csm_RequestOpen = TRUE;
    HSE_MU_WRITE(HSE_MU_TR_OFFSET, SHARED_ADDR(Descriptor));

    while ((pending == 0U) && (polls > 0U))
    {
        pending = HSE_MU_READ(HSE_MU_RSR_OFFSET) & CSM_HSE_CHANNEL_BIT;
        polls--;
    }

    if (pending != 0U)
    {
        const uint32 response = HSE_MU_READ(HSE_MU_RR_OFFSET);

        Csm_RequestOpen = FALSE;
        HSE_MEMORY_BARRIER();
        retVal = Csm_ResultFromResponse(response);
    }

    return retVal;
}

/* Everything that a request with a key needs: module ready, key installed, channel free. */
static Crypto_ResultType Csm_BeginWithKey(Csm_KeyIdType KeyId, uint32 * const KeyHandle)
{
    Crypto_ResultType retVal = CRYPTO_E_NOT_READY;

    *KeyHandle = HSE_KEY_HANDLE_INVALID;

    if (Csm_Ready == TRUE)
    {
        if ((Csm_Port_GetKeyHandle(KeyId, KeyHandle) != E_OK) ||
            (*KeyHandle == HSE_KEY_HANDLE_INVALID) || (HSE_KEY_CATALOG(*KeyHandle) == 0U))
        {
            /* Catalog 0 holds keys of NXP, which are not secret keys of this vehicle */
            retVal = CRYPTO_E_KEY_NOT_VALID;
        }
        else if (Csm_AcquireChannel() == FALSE)
        {
            retVal = CRYPTO_E_BUSY;
        }
        else
        {
            retVal = CRYPTO_E_OK; /* The request can be written */
        }
    }

    return retVal;
}

/*=====================================================================================
 * Internal: MAC service. ExpectedMac is NULL_PTR to generate a MAC, which is then in
 * Csm_HseShared.Output, and points to the received MAC to verify it.
 *====================================================================================*/
static Crypto_ResultType Csm_RunMac(
    Csm_KeyIdType   KeyId,
    const uint8   * const DataPtr,
    uint32          DataLength,
    const uint8   * const ExpectedMac,
    uint32          MacLength)
{
    uint32            keyHandle;
    uint8             direction = HSE_DIRECTION_GENERATE;
    Crypto_ResultType retVal    = Csm_BeginWithKey(KeyId, &keyHandle);

    if (retVal == CRYPTO_E_OK)
    {
        Csm_CopyIn(Csm_HseShared.Input, DataPtr, DataLength);

        if (ExpectedMac != NULL_PTR)
        {
            direction = Csm_FirmwareIds.DirectionVerify;
            Csm_CopyIn(Csm_HseShared.Output, ExpectedMac, MacLength);
        }
        else
        {
            Csm_Clear(Csm_HseShared.Output, MacLength);
        }
        Csm_HseShared.TagLength = MacLength;

        Csm_Put32(HSE_DESC_SERVICE_ID, HSE_SRV_ID_MAC);
        Csm_HseShared.Descriptor[HSE_MAC_DIRECTION] = direction;
        Csm_HseShared.Descriptor[HSE_MAC_ALGORITHM] = Csm_FirmwareIds.MacAlgorithmCmac;
        Csm_HseShared.Descriptor[HSE_MAC_CIPHER]    = HSE_ALGORITHM_AES;
        Csm_Put32(HSE_MAC_KEY_HANDLE, keyHandle);
        Csm_Put32(HSE_MAC_INPUT_LENGTH, DataLength);
        Csm_PutAddress(HSE_MAC_INPUT_ADDR, SHARED_ADDR(Input));
        Csm_PutAddress(HSE_MAC_TAG_LENGTH_ADDR, SHARED_ADDR(TagLength));
        Csm_PutAddress(HSE_MAC_TAG_ADDR, SHARED_ADDR(Output));

        retVal = Csm_Execute();
    }

    return retVal;
}

static void Csm_ReportFault(void)
{
    (void)Dem_SetEventStatus(DEM_EVENT_CSM_MAC_VERIFICATION_FAIL, DEM_EVENT_STATUS_FAILED);
}

/* Diagnosis of a request with a key. A key that is missing or that the HSE refuses is a fault
 * of the installation, not of the message */
static void Csm_ReportKeyRequest(Crypto_ResultType Result)
{
    if (Result == CRYPTO_E_KEY_NOT_VALID)
    {
        (void)Dem_SetEventStatus(DEM_EVENT_CSM_KEY_NOT_VALID, DEM_EVENT_STATUS_FAILED);
    }
    else if (Result == CRYPTO_E_OK)
    {
        (void)Dem_SetEventStatus(DEM_EVENT_CSM_KEY_NOT_VALID, DEM_EVENT_STATUS_PASSED);
    }
    else
    {
        Csm_ReportFault();
    }
}

/*=====================================================================================
 * Csm_Init
 *====================================================================================*/
Std_ReturnType Csm_Init(void)
{
    Std_ReturnType retVal = E_NOT_OK;
    uint32         status = 0U;
    uint32         polls  = CSM_HSE_MAX_POLLS;

    Csm_Ready = FALSE;

    if (Csm_Port_GetFirmwareIds(&Csm_FirmwareIds) != E_OK)
    {
        /* Without the identifiers of the firmware no request can be written */
    }
    else if (Csm_FirmwareIds.DirectionVerify == HSE_DIRECTION_GENERATE)
    {
        /* The HSE would generate a MAC in place of the check and report success for
         * every received one */
    }
    else
    {
        while ((status == 0U) && (polls > 0U))
        {
            status = HSE_MU_READ(HSE_MU_FSR_OFFSET) & HSE_STATUS_INIT_OK;
            polls--;
        }

        if (status != 0U)
        {
            Csm_Ready = TRUE;
            retVal    = E_OK;
        }
    }

    if (retVal != E_OK)
    {
        Csm_ReportFault();
    }

    return retVal;
}

/*=====================================================================================
 * Csm_MacGenerate
 *====================================================================================*/
Crypto_ResultType Csm_MacGenerate(
    Csm_KeyIdType   KeyId,
    const uint8   * const DataPtr,
    uint32          DataLength,
    uint8         * const MacPtr,
    uint32        * const MacLength)
{
    Crypto_ResultType retVal = CRYPTO_E_PARAM;
    uint32            size;

    if ((DataPtr == NULL_PTR) || (MacPtr == NULL_PTR) || (MacLength == NULL_PTR) ||
        (DataLength == 0U) || (DataLength > CSM_MAX_DATA_BYTES))
    {
        /* CRYPTO_E_PARAM */
    }
    else if (*MacLength < CSM_CMAC_TRUNCATED_BYTES)
    {
        retVal = CRYPTO_E_SMALL_BUFFER;
    }
    else
    {
        size = (*MacLength < CSM_CMAC_AES128_TAG_BYTES) ? *MacLength
                                                        : CSM_CMAC_AES128_TAG_BYTES;
        Csm_Clear(MacPtr, size);
        *MacLength = 0U;

        retVal = Csm_RunMac(KeyId, DataPtr, DataLength, NULL_PTR, CSM_CMAC_AES128_TAG_BYTES);

        if ((retVal == CRYPTO_E_OK) && (Csm_HseShared.TagLength != CSM_CMAC_AES128_TAG_BYTES))
        {
            retVal = CRYPTO_E_REFUSED;
        }

        if (retVal == CRYPTO_E_OK)
        {
            Csm_CopyOut(MacPtr, Csm_HseShared.Output, size);
            *MacLength = size;
        }
        Csm_ReportKeyRequest(retVal);
    }

    return retVal;
}

/*=====================================================================================
 * Csm_MacVerify
 *====================================================================================*/
Crypto_ResultType Csm_MacVerify(
    Csm_KeyIdType   KeyId,
    const uint8   * const DataPtr,
    uint32          DataLength,
    const uint8   * const MacPtr,
    uint32          MacLength)
{
    Crypto_ResultType retVal = CRYPTO_E_PARAM;

    if ((DataPtr == NULL_PTR) || (MacPtr == NULL_PTR) ||
        (DataLength == 0U) || (DataLength > CSM_MAX_DATA_BYTES) ||
        (MacLength < CSM_CMAC_TRUNCATED_BYTES) || (MacLength > CSM_CMAC_AES128_TAG_BYTES))
    {
        /* CRYPTO_E_PARAM */
    }
    else
    {
        retVal = Csm_RunMac(KeyId, DataPtr, DataLength, MacPtr, MacLength);

        if (retVal == CRYPTO_E_OK)
        {
            (void)Dem_SetEventStatus(DEM_EVENT_CSM_MAC_VERIFICATION_FAIL,
                                     DEM_EVENT_STATUS_PASSED);
        }
        Csm_ReportKeyRequest(retVal);
    }

    return retVal;
}

/*=====================================================================================
 * Csm_AES256_Encrypt
 *====================================================================================*/
Crypto_ResultType Csm_AES256_Encrypt(
    Csm_KeyIdType   KeyId,
    const uint8   * const IV,
    const uint8   * const PlainText,
    uint32          PlainLen,
    uint8         * const CipherText)
{
    Crypto_ResultType retVal = CRYPTO_E_PARAM;
    uint32            keyHandle;

    if ((IV == NULL_PTR) || (PlainText == NULL_PTR) || (CipherText == NULL_PTR) ||
        (PlainLen == 0U) || (PlainLen > CSM_MAX_DATA_BYTES) ||
        ((PlainLen % CSM_AES_BLOCK_BYTES) != 0U))
    {
        /* CRYPTO_E_PARAM */
    }
    else
    {
        retVal = Csm_BeginWithKey(KeyId, &keyHandle);

        if (retVal == CRYPTO_E_OK)
        {
            Csm_CopyIn(Csm_HseShared.Input, PlainText, PlainLen);
            Csm_CopyIn(Csm_HseShared.Iv, IV, CSM_AES_BLOCK_BYTES);
            Csm_Clear(Csm_HseShared.Output, PlainLen);

            Csm_Put32(HSE_DESC_SERVICE_ID, HSE_SRV_ID_SYM_CIPHER);
            Csm_HseShared.Descriptor[HSE_CIPHER_ALGORITHM]  = HSE_ALGORITHM_AES;
            Csm_HseShared.Descriptor[HSE_CIPHER_BLOCK_MODE] = HSE_BLOCK_MODE_CBC;
            Csm_HseShared.Descriptor[HSE_CIPHER_DIRECTION]  = HSE_DIRECTION_ENCRYPT;
            Csm_Put32(HSE_CIPHER_KEY_HANDLE, keyHandle);
            Csm_PutAddress(HSE_CIPHER_IV_ADDR, SHARED_ADDR(Iv));
            Csm_Put32(HSE_CIPHER_INPUT_LENGTH, PlainLen);
            Csm_PutAddress(HSE_CIPHER_INPUT_ADDR, SHARED_ADDR(Input));
            Csm_PutAddress(HSE_CIPHER_OUTPUT_ADDR, SHARED_ADDR(Output));

            retVal = Csm_Execute();

            if (retVal == CRYPTO_E_OK)
            {
                Csm_CopyOut(CipherText, Csm_HseShared.Output, PlainLen);
            }

            /* No plaintext stays in the shared memory. After a time-out the HSE may still
             * read it; the answer to that request is discarded */
            Csm_Clear(Csm_HseShared.Input, PlainLen);
        }
    }

    return retVal;
}

/*=====================================================================================
 * Csm_GenerateRandom
 *====================================================================================*/
Crypto_ResultType Csm_GenerateRandom(uint8 * const Buffer, uint32 Length)
{
    Crypto_ResultType retVal = CRYPTO_E_PARAM;
    uint32            request;

    if ((Buffer == NULL_PTR) || (Length == 0U) || (Length > CSM_MAX_RANDOM_BYTES))
    {
        /* CRYPTO_E_PARAM */
    }
    else if (Csm_Ready != TRUE)
    {
        retVal = CRYPTO_E_NOT_READY;
    }
    else if ((HSE_MU_READ(HSE_MU_FSR_OFFSET) & HSE_STATUS_RNG_INIT_OK) == 0U)
    {
        retVal = CRYPTO_E_ENTROPY_EXHAUSTED;
    }
    else if (Csm_AcquireChannel() == FALSE)
    {
        retVal = CRYPTO_E_BUSY;
    }
    else
    {
        request = (Length < HSE_MIN_RANDOM_BYTES) ? HSE_MIN_RANDOM_BYTES : Length;

        Csm_Clear(Csm_HseShared.Output, request);
        Csm_Put32(HSE_DESC_SERVICE_ID, HSE_SRV_ID_GET_RANDOM_NUM);
        Csm_HseShared.Descriptor[HSE_RNG_CLASS] = HSE_RNG_CLASS_PTG3;
        Csm_Put32(HSE_RNG_LENGTH, request);
        Csm_PutAddress(HSE_RNG_ADDR, SHARED_ADDR(Output));

        retVal = Csm_Execute();

        if (retVal == CRYPTO_E_OK)
        {
            Csm_CopyOut(Buffer, Csm_HseShared.Output, Length);
        }

        /* No random number stays in the shared memory */
        Csm_Clear(Csm_HseShared.Output, request);
    }

    return retVal;
}

#define CSM_STOP_SEC_CODE
#include "MemMap.h"
