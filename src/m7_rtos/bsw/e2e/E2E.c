/**
 * =====================================================================================
 * @file        E2E.c
 * @brief       AUTOSAR R25-11 End-to-End Protection Library Implementation
 *              Profile 5 (IPC frames) and Profile 22 (short frames of fixed length).
 *              Both CRCs use a 256-entry table in ROM.
 * @project     Autonomous Safety-Supervisor Gateway (SEooC)
 * @standards   ISO 26262-6 ASIL-D, AUTOSAR R25-11 SWS_E2ELibrary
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

#include "E2E.h"

/* MISRA C:2023 Rule 20.1 — MemMap open */
#define E2E_START_SEC_CONST_UNSPECIFIED
#include "MemMap.h"

/*=====================================================================================
 * CRC-16-CCITT Lookup Table (Polynomial: 0x1021)
 * Generated at compile-time equivalent; stored in ROM for deterministic timing.
 *====================================================================================*/
static const uint16 E2E_Crc16Table[256U] = {
    0x0000U, 0x1021U, 0x2042U, 0x3063U, 0x4084U, 0x50A5U, 0x60C6U, 0x70E7U,
    0x8108U, 0x9129U, 0xA14AU, 0xB16BU, 0xC18CU, 0xD1ADU, 0xE1CEU, 0xF1EFU,
    0x1231U, 0x0210U, 0x3273U, 0x2252U, 0x52B5U, 0x4294U, 0x72F7U, 0x62D6U,
    0x9339U, 0x8318U, 0xB37BU, 0xA35AU, 0xD3BDU, 0xC39CU, 0xF3FFU, 0xE3DEU,
    0x2462U, 0x3443U, 0x0420U, 0x1401U, 0x64E6U, 0x74C7U, 0x44A4U, 0x5485U,
    0xA56AU, 0xB54BU, 0x8528U, 0x9509U, 0xE5EEU, 0xF5CFU, 0xC5ACU, 0xD58DU,
    0x3653U, 0x2672U, 0x1611U, 0x0630U, 0x76D7U, 0x66F6U, 0x5695U, 0x46B4U,
    0xB75BU, 0xA77AU, 0x9719U, 0x8738U, 0xF7DFU, 0xE7FEU, 0xD79DU, 0xC7BCU,
    0x48C4U, 0x58E5U, 0x6886U, 0x78A7U, 0x0840U, 0x1861U, 0x2802U, 0x3823U,
    0xC9CCU, 0xD9EDU, 0xE98EU, 0xF9AFU, 0x8948U, 0x9969U, 0xA90AU, 0xB92BU,
    0x5AF5U, 0x4AD4U, 0x7AB7U, 0x6A96U, 0x1A71U, 0x0A50U, 0x3A33U, 0x2A12U,
    0xDBFDU, 0xCBDCU, 0xFBBFU, 0xEB9EU, 0x9B79U, 0x8B58U, 0xBB3BU, 0xAB1AU,
    0x6CA6U, 0x7C87U, 0x4CE4U, 0x5CC5U, 0x2C22U, 0x3C03U, 0x0C60U, 0x1C41U,
    0xEDAEU, 0xFD8FU, 0xCDECU, 0xDDCDU, 0xAD2AU, 0xBD0BU, 0x8D68U, 0x9D49U,
    0x7E97U, 0x6EB6U, 0x5ED5U, 0x4EF4U, 0x3E13U, 0x2E32U, 0x1E51U, 0x0E70U,
    0xFF9FU, 0xEFBEU, 0xDFDDU, 0xCFFCU, 0xBF1BU, 0xAF3AU, 0x9F59U, 0x8F78U,
    0x9188U, 0x81A9U, 0xB1CAU, 0xA1EBU, 0xD10CU, 0xC12DU, 0xF14EU, 0xE16FU,
    0x1080U, 0x00A1U, 0x30C2U, 0x20E3U, 0x5004U, 0x4025U, 0x7046U, 0x6067U,
    0x83B9U, 0x9398U, 0xA3FBU, 0xB3DAU, 0xC33DU, 0xD31CU, 0xE37FU, 0xF35EU,
    0x02B1U, 0x1290U, 0x22F3U, 0x32D2U, 0x4235U, 0x5214U, 0x6277U, 0x7256U,
    0xB5EAU, 0xA5CBU, 0x95A8U, 0x8589U, 0xF56EU, 0xE54FU, 0xD52CU, 0xC50DU,
    0x34E2U, 0x24C3U, 0x14A0U, 0x0481U, 0x7466U, 0x6447U, 0x5424U, 0x4405U,
    0xA7DBU, 0xB7FAU, 0x8799U, 0x97B8U, 0xE75FU, 0xF77EU, 0xC71DU, 0xD73CU,
    0x26D3U, 0x36F2U, 0x0691U, 0x16B0U, 0x6657U, 0x7676U, 0x4615U, 0x5634U,
    0xD94CU, 0xC96DU, 0xF90EU, 0xE92FU, 0x99C8U, 0x89E9U, 0xB98AU, 0xA9ABU,
    0x5844U, 0x4865U, 0x7806U, 0x6827U, 0x18C0U, 0x08E1U, 0x3882U, 0x28A3U,
    0xCB7DU, 0xDB5CU, 0xEB3FU, 0xFB1EU, 0x8BF9U, 0x9BD8U, 0xABBBU, 0xBB9AU,
    0x4A75U, 0x5A54U, 0x6A37U, 0x7A16U, 0x0AF1U, 0x1AD0U, 0x2AB3U, 0x3A92U,
    0xFD2EU, 0xED0FU, 0xDD6CU, 0xCD4DU, 0xBDAAU, 0xAD8BU, 0x9DE8U, 0x8DC9U,
    0x7C26U, 0x6C07U, 0x5C64U, 0x4C45U, 0x3CA2U, 0x2C83U, 0x1CE0U, 0x0CC1U,
    0xEF1FU, 0xFF3EU, 0xCF5DU, 0xDF7CU, 0xAF9BU, 0xBFBAU, 0x8FD9U, 0x9FF8U,
    0x6E17U, 0x7E36U, 0x4E55U, 0x5E74U, 0x2E93U, 0x3EB2U, 0x0ED1U, 0x1EF0U
};

/*=====================================================================================
 * CRC-8H2F Lookup Table (Polynomial: 0x2F)
 *====================================================================================*/
static const uint8 E2E_Crc8H2FTable[256U] = {
    0x00U, 0x2FU, 0x5EU, 0x71U, 0xBCU, 0x93U, 0xE2U, 0xCDU, 0x57U, 0x78U, 0x09U, 0x26U,
    0xEBU, 0xC4U, 0xB5U, 0x9AU, 0xAEU, 0x81U, 0xF0U, 0xDFU, 0x12U, 0x3DU, 0x4CU, 0x63U,
    0xF9U, 0xD6U, 0xA7U, 0x88U, 0x45U, 0x6AU, 0x1BU, 0x34U, 0x73U, 0x5CU, 0x2DU, 0x02U,
    0xCFU, 0xE0U, 0x91U, 0xBEU, 0x24U, 0x0BU, 0x7AU, 0x55U, 0x98U, 0xB7U, 0xC6U, 0xE9U,
    0xDDU, 0xF2U, 0x83U, 0xACU, 0x61U, 0x4EU, 0x3FU, 0x10U, 0x8AU, 0xA5U, 0xD4U, 0xFBU,
    0x36U, 0x19U, 0x68U, 0x47U, 0xE6U, 0xC9U, 0xB8U, 0x97U, 0x5AU, 0x75U, 0x04U, 0x2BU,
    0xB1U, 0x9EU, 0xEFU, 0xC0U, 0x0DU, 0x22U, 0x53U, 0x7CU, 0x48U, 0x67U, 0x16U, 0x39U,
    0xF4U, 0xDBU, 0xAAU, 0x85U, 0x1FU, 0x30U, 0x41U, 0x6EU, 0xA3U, 0x8CU, 0xFDU, 0xD2U,
    0x95U, 0xBAU, 0xCBU, 0xE4U, 0x29U, 0x06U, 0x77U, 0x58U, 0xC2U, 0xEDU, 0x9CU, 0xB3U,
    0x7EU, 0x51U, 0x20U, 0x0FU, 0x3BU, 0x14U, 0x65U, 0x4AU, 0x87U, 0xA8U, 0xD9U, 0xF6U,
    0x6CU, 0x43U, 0x32U, 0x1DU, 0xD0U, 0xFFU, 0x8EU, 0xA1U, 0xE3U, 0xCCU, 0xBDU, 0x92U,
    0x5FU, 0x70U, 0x01U, 0x2EU, 0xB4U, 0x9BU, 0xEAU, 0xC5U, 0x08U, 0x27U, 0x56U, 0x79U,
    0x4DU, 0x62U, 0x13U, 0x3CU, 0xF1U, 0xDEU, 0xAFU, 0x80U, 0x1AU, 0x35U, 0x44U, 0x6BU,
    0xA6U, 0x89U, 0xF8U, 0xD7U, 0x90U, 0xBFU, 0xCEU, 0xE1U, 0x2CU, 0x03U, 0x72U, 0x5DU,
    0xC7U, 0xE8U, 0x99U, 0xB6U, 0x7BU, 0x54U, 0x25U, 0x0AU, 0x3EU, 0x11U, 0x60U, 0x4FU,
    0x82U, 0xADU, 0xDCU, 0xF3U, 0x69U, 0x46U, 0x37U, 0x18U, 0xD5U, 0xFAU, 0x8BU, 0xA4U,
    0x05U, 0x2AU, 0x5BU, 0x74U, 0xB9U, 0x96U, 0xE7U, 0xC8U, 0x52U, 0x7DU, 0x0CU, 0x23U,
    0xEEU, 0xC1U, 0xB0U, 0x9FU, 0xABU, 0x84U, 0xF5U, 0xDAU, 0x17U, 0x38U, 0x49U, 0x66U,
    0xFCU, 0xD3U, 0xA2U, 0x8DU, 0x40U, 0x6FU, 0x1EU, 0x31U, 0x76U, 0x59U, 0x28U, 0x07U,
    0xCAU, 0xE5U, 0x94U, 0xBBU, 0x21U, 0x0EU, 0x7FU, 0x50U, 0x9DU, 0xB2U, 0xC3U, 0xECU,
    0xD8U, 0xF7U, 0x86U, 0xA9U, 0x64U, 0x4BU, 0x3AU, 0x15U, 0x8FU, 0xA0U, 0xD1U, 0xFEU,
    0x33U, 0x1CU, 0x6DU, 0x42U
};

#define E2E_STOP_SEC_CONST_UNSPECIFIED
#include "MemMap.h"

/* MISRA C:2023 Rule 20.1 — MemMap open for code */
#define E2E_START_SEC_CODE
#include "MemMap.h"

/*=====================================================================================
 * Internal Helper: CRC-16-CCITT Table Lookup
 *====================================================================================*/
uint16 E2E_CRC16_CCITT(
    const uint8 * const Data,
    uint16              Length,
    uint16              StartValue)
{
    uint16 crc = StartValue;
    uint16 index;

    if (Data == NULL_PTR)
    {
        /* MISRA C:2023 Rule 15.5 — single exit with error value */
        crc = 0x0000U;
    }
    else
    {
        for (index = 0U; index < Length; index++)
        {
            uint8 tableIdx = (uint8)(((crc >> 8U) ^ Data[index]) & 0xFFU);
            crc = (uint16)((crc << 8U) ^ E2E_Crc16Table[tableIdx]);
        }
    }

    return crc;
}

/*=====================================================================================
 * Internal Helper: CRC-8H2F Table Lookup
 *====================================================================================*/
uint8 E2E_CRC8_H2F(
    const uint8 * const Data,
    uint16              Length,
    uint8               StartValue,
    boolean             IsFirst)
{
    uint8  crc = 0x00U;
    uint16 index;

    if (Data != NULL_PTR)
    {
        /* A continued calculation first removes the final XOR of the previous block */
        crc = (IsFirst == TRUE) ? StartValue : (uint8)(StartValue ^ 0xFFU);

        for (index = 0U; index < Length; index++)
        {
            crc = E2E_Crc8H2FTable[(uint8)(crc ^ Data[index])];
        }

        crc = (uint8)(crc ^ 0xFFU);
    }

    return crc;
}

/*=====================================================================================
 * Internal Helper: is the header inside the frame, and does the length match?
 *====================================================================================*/
static boolean E2E_IsLayoutValid(
    uint16 OffsetBits,
    uint16 DataLengthBits,
    uint16 HeaderBytes,
    uint16 LengthBytes)
{
    boolean      valid       = FALSE;
    const uint32 offsetBytes = (uint32)OffsetBits / 8U;

    if (((OffsetBits % 8U) == 0U) && ((DataLengthBits % 8U) == 0U) &&
        (((uint32)DataLengthBits / 8U) == (uint32)LengthBytes) &&
        ((offsetBytes + (uint32)HeaderBytes) <= (uint32)LengthBytes))
    {
        valid = TRUE;
    }

    return valid;
}

/*=====================================================================================
 * Internal Helper: status from the counter step (called only after a correct CRC)
 *====================================================================================*/
static E2E_PCheckStatusType E2E_StatusFromDelta(uint8 Delta, uint8 MaxDeltaCounter)
{
    E2E_PCheckStatusType status;

    if (Delta == 0U)
    {
        status = E2E_P_STATUS_REPEATED;
    }
    else if (Delta == 1U)
    {
        status = E2E_P_STATUS_OK;
    }
    else if (Delta <= MaxDeltaCounter)
    {
        status = E2E_P_STATUS_OKSOMELOST;
    }
    else
    {
        status = E2E_P_STATUS_WRONGSEQUENCE;
    }

    return status;
}

/*=====================================================================================
 * Internal Helper: Profile 5 CRC
 *  Order: bytes before the header, bytes after the CRC field, Data ID low, Data ID high.
 *====================================================================================*/
static uint16 E2E_P5ComputeCrc(
    const E2E_P5ConfigType * const Config,
    const uint8            * const Data,
    uint16                         Length)
{
    const uint16 offset  = (uint16)(Config->Offset / 8U);
    const uint16 restPos = (uint16)(offset + E2E_P5_CRC_BYTES);
    uint8        dataId[2U];
    uint16       crc     = 0xFFFFU;

    dataId[0U] = (uint8)(Config->DataID & 0xFFU);
    dataId[1U] = (uint8)(Config->DataID >> 8U);

    if (offset > 0U)
    {
        crc = E2E_CRC16_CCITT(Data, offset, crc);
    }
    crc = E2E_CRC16_CCITT(&Data[restPos], (uint16)(Length - restPos), crc);
    crc = E2E_CRC16_CCITT(dataId, 2U, crc);

    return crc;
}

/*=====================================================================================
 * E2E Profile 5 — Init
 *====================================================================================*/
Std_ReturnType E2E_P5ProtectInit(E2E_P5ProtectStateType * const State)
{
    Std_ReturnType retVal = E_NOT_OK;

    if (State != NULL_PTR)
    {
        State->Counter = 0U;
        retVal         = E_OK;
    }

    return retVal;
}

Std_ReturnType E2E_P5CheckInit(E2E_P5CheckStateType * const State)
{
    Std_ReturnType retVal = E_NOT_OK;

    if (State != NULL_PTR)
    {
        State->Counter = E2E_P5_COUNTER_INIT_CHECK;
        retVal         = E_OK;
    }

    return retVal;
}

/*=====================================================================================
 * E2E Profile 5 — Protect
 *====================================================================================*/
Std_ReturnType E2E_P5Protect(
    const E2E_P5ConfigType    * const Config,
    E2E_P5ProtectStateType    * const State,
    uint8                     * const Data,
    uint16                            Length)
{
    Std_ReturnType retVal = E_NOT_OK;
    uint16         offset;
    uint16         crc;

    if ((Config == NULL_PTR) || (State == NULL_PTR) || (Data == NULL_PTR))
    {
        retVal = E_NOT_OK;
    }
    else if ((Length > E2E_P5_MAX_DATA_BYTES) ||
             (E2E_IsLayoutValid(Config->Offset, Config->DataLength,
                                E2E_P5_HEADER_BYTES, Length) == FALSE))
    {
        retVal = E_NOT_OK;
    }
    else
    {
        offset = (uint16)(Config->Offset / 8U);

        Data[offset + 2U] = State->Counter;

        crc = E2E_P5ComputeCrc(Config, Data, Length);

        Data[offset]      = (uint8)(crc & 0xFFU);
        Data[offset + 1U] = (uint8)(crc >> 8U);

        /* 8-bit counter: 0..255, then 0 again */
        State->Counter = (uint8)((State->Counter + 1U) & 0xFFU);

        retVal = E_OK;
    }

    return retVal;
}

/*=====================================================================================
 * E2E Profile 5 — Check
 *====================================================================================*/
Std_ReturnType E2E_P5Check(
    const E2E_P5ConfigType    * const Config,
    E2E_P5CheckStateType      * const State,
    const uint8               * const Data,
    uint16                            Length,
    E2E_PCheckStatusType      * const Status)
{
    Std_ReturnType retVal = E_NOT_OK;
    uint16         offset;
    uint16         receivedCrc;
    uint8          receivedCounter;
    uint8          delta;

    if (Status == NULL_PTR)
    {
        /* Status output unavailable — reject without dereference (CERT EXP34-C) */
        retVal = E_NOT_OK;
    }
    else if ((Config == NULL_PTR) || (State == NULL_PTR) || (Data == NULL_PTR))
    {
        *Status = E2E_P_STATUS_ERROR;
    }
    else if ((Length > E2E_P5_MAX_DATA_BYTES) ||
             (E2E_IsLayoutValid(Config->Offset, Config->DataLength,
                                E2E_P5_HEADER_BYTES, Length) == FALSE))
    {
        *Status = E2E_P_STATUS_ERROR;
    }
    else
    {
        offset          = (uint16)(Config->Offset / 8U);
        receivedCrc     = (uint16)((uint16)Data[offset] |
                                   (uint16)((uint16)Data[offset + 1U] << 8U));
        receivedCounter = Data[offset + 2U];

        if (E2E_P5ComputeCrc(Config, Data, Length) != receivedCrc)
        {
            /* Corrupted, or protected with another Data ID: the counter is not trusted */
            *Status = E2E_P_STATUS_ERROR;
        }
        else
        {
            delta          = (uint8)((receivedCounter - State->Counter) & 0xFFU);
            *Status        = E2E_StatusFromDelta(delta, Config->MaxDeltaCounter);
            State->Counter = receivedCounter;
        }

        retVal = E_OK;
    }

    return retVal;
}

/*=====================================================================================
 * Internal Helper: Profile 22 CRC
 *  Order: bytes before the header, bytes after the CRC byte, Data ID of this counter.
 *====================================================================================*/
static uint8 E2E_P22ComputeCrc(
    const E2E_P22ConfigType * const Config,
    const uint8             * const Data,
    uint16                          Length,
    uint8                           Counter)
{
    const uint16 offset  = (uint16)(Config->Offset / 8U);
    const uint16 restPos = (uint16)(offset + 1U);
    uint8        crc     = 0xFFU;
    boolean      isFirst = TRUE;

    if (offset > 0U)
    {
        crc     = E2E_CRC8_H2F(Data, offset, crc, isFirst);
        isFirst = FALSE;
    }
    crc = E2E_CRC8_H2F(&Data[restPos], (uint16)(Length - restPos), crc, isFirst);
    crc = E2E_CRC8_H2F(&Config->DataIDList[Counter & E2E_P22_COUNTER_MASK], 1U, crc, FALSE);

    return crc;
}

/*=====================================================================================
 * E2E Profile 22 — Init
 *====================================================================================*/
Std_ReturnType E2E_P22ProtectInit(E2E_P22ProtectStateType * const State)
{
    Std_ReturnType retVal = E_NOT_OK;

    if (State != NULL_PTR)
    {
        State->Counter = 0U;
        retVal         = E_OK;
    }

    return retVal;
}

Std_ReturnType E2E_P22CheckInit(E2E_P22CheckStateType * const State)
{
    Std_ReturnType retVal = E_NOT_OK;

    if (State != NULL_PTR)
    {
        State->Counter = E2E_P22_COUNTER_INIT_CHECK;
        retVal         = E_OK;
    }

    return retVal;
}

/*=====================================================================================
 * E2E Profile 22 — Protect
 *====================================================================================*/
Std_ReturnType E2E_P22Protect(
    const E2E_P22ConfigType   * const Config,
    E2E_P22ProtectStateType   * const State,
    uint8                     * const Data,
    uint16                            Length)
{
    Std_ReturnType retVal = E_NOT_OK;
    uint16         offset;
    uint8          counter;

    if ((Config == NULL_PTR) || (State == NULL_PTR) || (Data == NULL_PTR))
    {
        retVal = E_NOT_OK;
    }
    else if (E2E_IsLayoutValid(Config->Offset, Config->DataLength,
                               E2E_P22_HEADER_BYTES, Length) == FALSE)
    {
        retVal = E_NOT_OK;
    }
    else
    {
        offset  = (uint16)(Config->Offset / 8U);
        counter = (uint8)((State->Counter + 1U) & E2E_P22_COUNTER_MASK);

        /* The high nibble of this byte is user data and stays as it is */
        Data[offset + 1U] = (uint8)((Data[offset + 1U] & 0xF0U) | counter);
        Data[offset]      = E2E_P22ComputeCrc(Config, Data, Length, counter);

        State->Counter = counter;

        retVal = E_OK;
    }

    return retVal;
}

/*=====================================================================================
 * E2E Profile 22 — Check
 *====================================================================================*/
Std_ReturnType E2E_P22Check(
    const E2E_P22ConfigType   * const Config,
    E2E_P22CheckStateType     * const State,
    const uint8               * const Data,
    uint16                            Length,
    E2E_PCheckStatusType      * const Status)
{
    Std_ReturnType retVal = E_NOT_OK;
    uint16         offset;
    uint8          receivedCounter;
    uint8          delta;

    if (Status == NULL_PTR)
    {
        /* Status output unavailable — reject without dereference (CERT EXP34-C) */
        retVal = E_NOT_OK;
    }
    else if ((Config == NULL_PTR) || (State == NULL_PTR) || (Data == NULL_PTR))
    {
        *Status = E2E_P_STATUS_ERROR;
    }
    else if (E2E_IsLayoutValid(Config->Offset, Config->DataLength,
                               E2E_P22_HEADER_BYTES, Length) == FALSE)
    {
        *Status = E2E_P_STATUS_ERROR;
    }
    else
    {
        offset          = (uint16)(Config->Offset / 8U);
        receivedCounter = (uint8)(Data[offset + 1U] & E2E_P22_COUNTER_MASK);

        if (E2E_P22ComputeCrc(Config, Data, Length, receivedCounter) != Data[offset])
        {
            *Status = E2E_P_STATUS_ERROR;
        }
        else
        {
            delta          = (uint8)((receivedCounter - State->Counter) &
                                     E2E_P22_COUNTER_MASK);
            *Status        = E2E_StatusFromDelta(delta, Config->MaxDeltaCounter);
            State->Counter = receivedCounter;
        }

        retVal = E_OK;
    }

    return retVal;
}

#define E2E_STOP_SEC_CODE
#include "MemMap.h"
