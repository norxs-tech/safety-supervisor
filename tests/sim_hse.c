/**
 * =====================================================================================
 * @file        sim_hse.c
 * @brief       Model of the HSE of the NXP S32G for the unit tests, see sim_hse.h.
 * @project     Autonomous Safety-Supervisor Gateway (SEooC)
 * @standards   ISO 26262-6 (unit verification)
 * @author      norxs-lab
 * @copyright   (c) 2026 norxs Technology LLC. All rights reserved.
 *              Contact: contact@norxs.com | https://www.norxs.com/
 * @license     SPDX-License-Identifier: LicenseRef-norxs-RI-1.0
 * =====================================================================================
 */

#include <string.h>
#include "sim_hse.h"
#include "Csm_Hse.h"      /* shared memory, prototypes of the port and of the registers */

/*=====================================================================================
 * Descriptors, packed and little endian
 *====================================================================================*/
typedef struct __attribute__((packed))
{
    uint32 ServiceId;
    uint8  Reserved0[4];
    uint8  AccessMode;
    uint8  StreamId;
    uint8  Direction;
    uint8  ScatterGather;
    uint8  MacAlgorithm;
    uint8  Reserved1[3];
    uint8  CipherAlgorithm;
    uint8  Reserved2[11];
    uint32 KeyHandle;
    uint32 InputLength;
    uint64 Input;
    uint64 TagLength;
    uint64 Tag;
} MacRequestType;

typedef struct __attribute__((packed))
{
    uint32 ServiceId;
    uint8  Reserved0[4];
    uint8  AccessMode;
    uint8  StreamId;
    uint8  Algorithm;
    uint8  BlockMode;
    uint8  Direction;
    uint8  ScatterGather;
    uint8  Reserved1[2];
    uint32 KeyHandle;
    uint64 Iv;
    uint32 InputLength;
    uint64 Input;
    uint64 Output;
} CipherRequestType;

typedef struct __attribute__((packed))
{
    uint32 ServiceId;
    uint8  Reserved0[4];
    uint8  Class;
    uint8  Reserved1[3];
    uint32 Length;
    uint64 Output;
} RandomRequestType;

_Static_assert(sizeof(MacRequestType) == 60U, "MAC request");
_Static_assert(sizeof(CipherRequestType) == 48U, "Cipher request");
_Static_assert(sizeof(RandomRequestType) == 24U, "Random number request");

#define DESCRIPTOR_BYTES        (256U)
#define SHARED_START            (0x34158000U)    /* bus address of the shared memory     */

#define CHANNEL_1               (0x00000002U)
#define OTHER_CHANNELS          (0x0000FFFDU)

#define RESPONSE_OK             (0x55A5AA33U)
#define RESPONSE_VERIFY_FAILED  (0x55A5A164U)
#define RESPONSE_INVALID_PARAM  (0x55A5A399U)
#define RESPONSE_INVALID_ADDR   (0x55A5A26AU)
#define RESPONSE_NOT_SUPPORTED  (0xAA55A11EU)
#define RESPONSE_KEY_EMPTY      (0xA5AA5317U)

/* Values that NXP publishes with the firmware only. These two are invented. */
#define FIRMWARE_CMAC           (0x5AU)
#define FIRMWARE_VERIFY         (0x3CU)
#define GENERATE                (1U)

SimHse_StateType SimHse;

void SimHse_Start(void)
{
    SimHse = (SimHse_StateType){
        .InitOk = TRUE, .RngOk = TRUE, .Delay = 3U, .ReturnedTagLength = SIM_HSE_TAG_BYTES,
        .PortFirmwareIds = E_OK, .PortVerify = FIRMWARE_VERIFY,
        .PortKey = E_OK, .PortKeyHandle = SIM_HSE_KEY_HANDLE };
}

/*=====================================================================================
 * Stand-ins for the calculations of the HSE
 *====================================================================================*/
static uint32 mix(uint32 State, uint32 Value)
{
    State = (State ^ Value) * 0x01000193U;
    return State ^ (State >> 15U);
}

void SimHse_Tag(const uint8 *Data, uint32 Length, uint8 Tag[SIM_HSE_TAG_BYTES])
{
    uint32 lane;
    uint32 i;

    for (lane = 0U; lane < 4U; lane++)
    {
        uint32 state = mix(mix(0x811C9DC5U + lane, SIM_HSE_KEY_HANDLE), Length);

        for (i = 0U; i < Length; i++) { state = mix(state, Data[i]); }
        state = mix(state, lane);
        for (i = 0U; i < 4U; i++) { Tag[(4U * lane) + i] = (uint8)(state >> (8U * i)); }
    }
}

void SimHse_Cipher(const uint8 *Iv, const uint8 *Input, uint32 Length, uint8 *Output)
{
    uint32 state = 0x811C9DC5U;
    uint32 i;

    for (i = 0U; i < CSM_AES_BLOCK_BYTES; i++) { state = mix(state, Iv[i]); }
    for (i = 0U; i < Length; i++)
    {
        state     = mix(state, Input[i]);
        Output[i] = (uint8)(state >> 8U);
    }
}

uint8 SimHse_Random(uint32 Index)
{
    return (uint8)(0xA5U + (7U * Index));
}

/*=====================================================================================
 * Services
 *====================================================================================*/

/* Host address of a bus address, NULL when the range is not in the shared memory */
static uint8 *shared(uint64 Address, uint32 Length)
{
    uint8 *result = NULL;

    if ((Address >= SHARED_START) &&
        ((Address + Length) <= (SHARED_START + (uint64)sizeof(Csm_HseShared))))
    {
        result = (uint8 *)(uintptr_t)&Csm_HseShared + (size_t)(Address - SHARED_START);
    }
    else
    {
        SimHse.Errors++;
    }
    return result;
}

static void expect_zero(const uint8 *Bytes, uint32 Length)
{
    uint32 i;

    for (i = 0U; i < Length; i++)
    {
        if (Bytes[i] != 0U) { SimHse.Errors++; }
    }
}

static uint32 run_mac(const uint8 *Descriptor)
{
    MacRequestType request;
    uint8          tag[SIM_HSE_TAG_BYTES];
    const uint8   *input;
    uint8         *length;
    uint8         *buffer;
    uint32         size     = 0U;
    uint32         response = RESPONSE_INVALID_PARAM;

    (void)memcpy(&request, Descriptor, sizeof(request));
    expect_zero(&Descriptor[sizeof(request)], (uint32)(DESCRIPTOR_BYTES - sizeof(request)));
    expect_zero(request.Reserved0, sizeof(request.Reserved0));
    expect_zero(request.Reserved1, sizeof(request.Reserved1));
    expect_zero(request.Reserved2, sizeof(request.Reserved2));

    input  = shared(request.Input, request.InputLength);
    length = shared(request.TagLength, sizeof(size));
    if ((input == NULL) || (length == NULL)) { return RESPONSE_INVALID_ADDR; }

    (void)memcpy(&size, length, sizeof(size));
    buffer = shared(request.Tag, size);
    if (buffer == NULL) { return RESPONSE_INVALID_ADDR; }

    if ((request.AccessMode != 0U) || (request.StreamId != 0U) || (request.ScatterGather != 0U) ||
        (request.MacAlgorithm != FIRMWARE_CMAC) || (request.CipherAlgorithm != 0x10U) ||
        (size == 0U) || (size > SIM_HSE_TAG_BYTES))
    {
        SimHse.Errors++;
    }
    else if (request.KeyHandle != SIM_HSE_KEY_HANDLE)
    {
        response = RESPONSE_KEY_EMPTY;
    }
    else
    {
        SimHse_Tag(input, request.InputLength, tag);
        if (request.Direction == GENERATE)
        {
            (void)memcpy(buffer, tag, size);
            (void)memcpy(length, &SimHse.ReturnedTagLength, sizeof(size));
            response = RESPONSE_OK;
        }
        else if (request.Direction == FIRMWARE_VERIFY)
        {
            response = (memcmp(buffer, tag, size) == 0) ? RESPONSE_OK : RESPONSE_VERIFY_FAILED;
        }
        else
        {
            SimHse.Errors++;
        }
    }
    return response;
}

static uint32 run_cipher(const uint8 *Descriptor)
{
    CipherRequestType request;
    const uint8      *input;
    const uint8      *iv;
    uint8            *output;
    uint32            response = RESPONSE_INVALID_PARAM;

    (void)memcpy(&request, Descriptor, sizeof(request));
    expect_zero(&Descriptor[sizeof(request)], (uint32)(DESCRIPTOR_BYTES - sizeof(request)));
    expect_zero(request.Reserved0, sizeof(request.Reserved0));
    expect_zero(request.Reserved1, sizeof(request.Reserved1));

    input  = shared(request.Input, request.InputLength);
    output = shared(request.Output, request.InputLength);
    iv     = shared(request.Iv, CSM_AES_BLOCK_BYTES);
    if ((input == NULL) || (output == NULL) || (iv == NULL)) { return RESPONSE_INVALID_ADDR; }

    /* AES, CBC, encrypt, whole blocks */
    if ((request.AccessMode != 0U) || (request.StreamId != 0U) || (request.ScatterGather != 0U) ||
        (request.Algorithm != 0x10U) || (request.BlockMode != 2U) || (request.Direction != 1U) ||
        (request.InputLength == 0U) || ((request.InputLength % CSM_AES_BLOCK_BYTES) != 0U))
    {
        SimHse.Errors++;
    }
    else if (request.KeyHandle != SIM_HSE_KEY_HANDLE)
    {
        response = RESPONSE_KEY_EMPTY;
    }
    else
    {
        SimHse_Cipher(iv, input, request.InputLength, output);
        response = RESPONSE_OK;
    }
    return response;
}

static uint32 run_random(const uint8 *Descriptor)
{
    RandomRequestType request;
    uint8            *output;
    uint32            i;

    (void)memcpy(&request, Descriptor, sizeof(request));
    expect_zero(&Descriptor[sizeof(request)], (uint32)(DESCRIPTOR_BYTES - sizeof(request)));
    expect_zero(request.Reserved0, sizeof(request.Reserved0));
    expect_zero(request.Reserved1, sizeof(request.Reserved1));

    SimHse.RandomLength = request.Length;
    output = shared(request.Output, request.Length);
    if (output == NULL) { return RESPONSE_INVALID_ADDR; }

    if ((request.Class != 2U) || (request.Length < 32U) || (request.Length > 512U))
    {
        SimHse.Errors++;
        return RESPONSE_INVALID_PARAM;
    }
    for (i = 0U; i < request.Length; i++) { output[i] = SimHse_Random(i); }
    return RESPONSE_OK;
}

static uint32 run_service(uint32 Address)
{
    const uint8 *descriptor = shared(Address, DESCRIPTOR_BYTES);
    uint32       service    = 0U;
    uint32       response;

    if (descriptor == NULL) { return RESPONSE_INVALID_ADDR; }

    (void)memcpy(&service, descriptor, sizeof(service));
    switch (service)
    {
        case 0x00A50201U: response = run_mac(descriptor);    break;
        case 0x00A50203U: response = run_cipher(descriptor); break;
        case 0x00000300U: response = run_random(descriptor); break;
        default:
            SimHse.Errors++;
            response = RESPONSE_NOT_SUPPORTED;
            break;
    }
    return response;
}

/*=====================================================================================
 * Message unit
 *====================================================================================*/
void SimHse_AnswerNow(void)
{
    if (SimHse.Open == TRUE)
    {
        SimHse.Open    = FALSE;
        SimHse.Pending = TRUE;
    }
}

uint32 SimHse_ReadRegister(uint32 Offset)
{
    uint32 value = 0U;

    SimHse.Reads++;
    switch (Offset)
    {
        case 0x104U:   /* FSR: busy channels and status of the firmware */
            value = OTHER_CHANNELS;
            if ((SimHse.Busy == TRUE) ||
                ((SimHse.Open == TRUE) && (SimHse.Lost == FALSE))) { value |= CHANNEL_1; }
            if (SimHse.RngOk == TRUE)  { value |= 0x00200000U; }
            if (SimHse.InitOk == TRUE) { value |= 0x01000000U; }
            break;

        case 0x124U:   /* TSR: transmit registers that are empty */
            value = (SimHse.Full == TRUE) ? 0U : CHANNEL_1;
            break;

        case 0x12CU:   /* RSR: responses that have not been read */
            if ((SimHse.Open == TRUE) && (SimHse.Silent == FALSE))
            {
                if (SimHse.Delay == 0U) { SimHse_AnswerNow(); }
                else                    { SimHse.Delay--; }
            }
            value = OTHER_CHANNELS;
            if ((SimHse.Pending == TRUE) || (SimHse.Stuck == TRUE)) { value |= CHANNEL_1; }
            break;

        case 0x284U:   /* RR of channel 1; reading clears the flag */
            if ((SimHse.Pending == FALSE) && (SimHse.Stuck == FALSE)) { SimHse.Errors++; }
            value          = SimHse.Response;
            SimHse.Pending = FALSE;
            break;

        default:
            SimHse.Errors++;
            break;
    }
    return value;
}

void SimHse_WriteRegister(uint32 Offset, uint32 Value)
{
    if ((Offset != 0x204U) || (SimHse.Open == TRUE) || (SimHse.Pending == TRUE))
    {
        /* Not TR of channel 1, or a second request before the answer to the first */
        SimHse.Errors++;
    }
    else
    {
        SimHse.Requests++;
        SimHse.Open     = TRUE;
        SimHse.Response = run_service(Value);
        if (SimHse.Force == TRUE) { SimHse.Response = SimHse.ForcedResponse; }
    }
}

/*=====================================================================================
 * Port of the crypto service manager
 *====================================================================================*/
Std_ReturnType Csm_Port_GetFirmwareIds(Csm_HseFirmwareIdsType * const Ids)
{
    Ids->MacAlgorithmCmac = FIRMWARE_CMAC;
    Ids->DirectionVerify  = SimHse.PortVerify;
    return SimHse.PortFirmwareIds;
}

Std_ReturnType Csm_Port_GetKeyHandle(Csm_KeyIdType KeyId, uint32 * const KeyHandle)
{
    (void)KeyId;
    *KeyHandle = SimHse.PortKeyHandle;
    return SimHse.PortKey;
}
