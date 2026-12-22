/**
 * =====================================================================================
 * @file        test_main.c
 * @brief       Host-native unit-test suite for CI (compiled with ASan + UBSan).
 *
 *              Test inventory (each test is a separate ctest case):
 *                crc-kat      CRC-16-CCITT known-answer test ("123456789" → 0x29B1)
 *                e2e-p5       Profile 5: AUTOSAR example vectors, counter, every bit flip
 *                e2e-p22      Profile 22: AUTOSAR example vectors, counter, every bit flip
 *                e2e-null     Defensive null-pointer rejection (CERT EXP34-C)
 *                ipc          Ring buffer round-trip / corruption / empty / full
 *                asild        ASIL D bitwise redundancy macros
 *                wdgm         Alive supervision OK / starvation FAILED / deadline EXPIRED
 *                dem          Debounce confirmation, UDS status bits, invalid rejection
 *                sbst         RAM March C- self-test (healthy pass + param rejection)
 *                arbitrator   Envelope, debounce clamp, NaN rejection, 10ms task chain
 *                dynamics     Sensor input port, redundancy and yaw plausibility
 *                ota          Trial boot, commit count, rollback, unsigned image
 *                idps         Byte order, allow-list, MAC, length, rate limit
 *
 * @project     Autonomous Safety-Supervisor Gateway (SEooC)
 * @standards   ISO 26262-6 ASIL D, AUTOSAR R25-11
 * @author      norxs-lab
 * @copyright   (c) 2026 norxs Technology LLC. All rights reserved.
 * @license     SPDX-License-Identifier: LicenseRef-norxs-RI-1.0
 * @history
 * Version      Date        Author          Modification
 * 0.9.1        2026-06-11  norxs-lab       Expanded suite: KAT, negative, WdgM, DEM
 * 0.10.0       2026-12-22  norxs-lab       AUTOSAR vectors; arbitrator, dynamics, OTA, IDPS
 * =====================================================================================
 */
#include <stdio.h>
#include <string.h>
#include <stdint.h>
#include "Platform_Types.h"
#include "E2E.h"
#include "IPC_RingBuffer.h"
#include "WdgM.h"
#include "Dem.h"
#include "Sbst.h"
#include "Os_Tick.h"
#include "OtaRollback.h"
#include "Csm.h"
#include "Rte_SafetyArbitrator.h"
#include "SwcVehicleDynamics.h"
#include "SwcSafeStateMgr.h"
#include "app_idps.h"
#include <math.h>

#define PASS 0
#define FAIL 1

#define CHECK(cond, msg)                                          \
    do {                                                          \
        if (!(cond)) { printf("FAIL: %s\n", (msg)); return FAIL; }\
    } while (0)

/*=====================================================================================
 * Host replacements for target services
 *====================================================================================*/
static uint32            Test_TickMs;
static Crypto_ResultType Test_MacResult;
static uint32            Test_OtaNv[OTA_NV_WORDS];
static boolean           Test_OtaSigned;
static boolean           Test_OtaWatchdog;
static OTA_BankType      Test_OtaBank;
static uint32            Test_OtaResets;

uint32 Os_GetTickMs(void) { return Test_TickMs; }

Crypto_ResultType Csm_MacVerify(Csm_KeyIdType KeyId, const uint8 * const DataPtr,
                                uint32 DataLength, const uint8 * const MacPtr,
                                uint32 MacLength)
{
    (void)KeyId; (void)DataPtr; (void)DataLength; (void)MacPtr; (void)MacLength;
    return Test_MacResult;
}

boolean OTA_Port_IsBankBSigned(void)        { return Test_OtaSigned; }
boolean OTA_Port_WasWatchdogReset(void)     { return Test_OtaWatchdog; }
void    OTA_Port_ClearWatchdogReset(void)   { Test_OtaWatchdog = FALSE; }
void    OTA_Port_SelectBank(OTA_BankType b) { Test_OtaBank = b; }
uint32  OTA_Port_ReadNv(uint32 i)           { return Test_OtaNv[i]; }
void    OTA_Port_WriteNv(uint32 i, uint32 v) { Test_OtaNv[i] = v; }
void    OTA_Port_SystemReset(void)          { Test_OtaResets++; }

/*=====================================================================================
 * crc-kat: CRC-16-CCITT known-answer test
 *  Reference vector: CRC-16/CCITT-FALSE("123456789") = 0x29B1
 *  (init 0xFFFF, poly 0x1021, no reflection, no final XOR)
 *====================================================================================*/
static int test_crc_kat(void)
{
    static const uint8 vector[9] = { '1','2','3','4','5','6','7','8','9' };

    const uint16 crc = E2E_CRC16_CCITT(vector, 9U, 0xFFFFU);
    CHECK(crc == 0x29B1U, "CRC-16-CCITT KAT mismatch (expected 0x29B1)");

    /* Null input must return safe value, not crash */
    CHECK(E2E_CRC16_CCITT(NULL_PTR, 9U, 0xFFFFU) == 0x0000U,
          "CRC null-input handling");

    /* Zero-length input returns the start value unchanged */
    CHECK(E2E_CRC16_CCITT(vector, 0U, 0xFFFFU) == 0xFFFFU,
          "CRC zero-length handling");

    printf("PASS: CRC-16-CCITT known-answer test (0x29B1)\n");
    return PASS;
}

/*=====================================================================================
 * e2e-p5: Profile 5
 *====================================================================================*/
static int test_e2e_p5(void)
{
    /* Example vectors of AUTOSAR PRS_E2EProtocol, Profile 5: Data ID 0x1234, counter 0,
     * user data zero */
    static const uint8 vecShort[8]   = { 0x1CU, 0xCAU, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U };
    static const uint8 vecOffset[16] = { 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U,
                                         0x28U, 0x91U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U };
    E2E_P5ConfigType cfg = { .Offset = 0U, .DataLength = 64U, .DataID = 0x1234U,
                             .MaxDeltaCounter = E2E_P5_MAX_DELTA_COUNTER };
    E2E_P5ConfigType other;
    E2E_P5ProtectStateType tx;
    E2E_P5CheckStateType rx;
    E2E_PCheckStatusType status = E2E_P_STATUS_ERROR;
    uint8 buf[16] = { 0U };
    uint32 i;

    /* 1. Known answers */
    CHECK(E2E_P5ProtectInit(&tx) == E_OK, "P5ProtectInit");
    CHECK(E2E_P5Protect(&cfg, &tx, buf, 8U) == E_OK, "P5Protect");
    CHECK(memcmp(buf, vecShort, 8U) == 0, "P5 example vector, offset 0");

    cfg.Offset = 64U;
    cfg.DataLength = 128U;
    (void)memset(buf, 0, sizeof(buf));
    CHECK(E2E_P5ProtectInit(&tx) == E_OK, "P5ProtectInit");
    CHECK(E2E_P5Protect(&cfg, &tx, buf, 16U) == E_OK, "P5Protect, offset 8");
    CHECK(memcmp(buf, vecOffset, 16U) == 0, "P5 example vector, offset 8 bytes");

    /* 2. The first frame is OK, the same frame again is REPEATED */
    CHECK(E2E_P5CheckInit(&rx) == E_OK, "P5CheckInit");
    CHECK(E2E_P5Check(&cfg, &rx, buf, 16U, &status) == E_OK, "P5Check");
    CHECK(status == E2E_P_STATUS_OK, "P5 first frame not OK");
    CHECK(E2E_P5Check(&cfg, &rx, buf, 16U, &status) == E_OK, "P5Check, repeated");
    CHECK(status == E2E_P_STATUS_REPEATED, "P5 repetition not detected");

    /* 3. Every single-bit error is detected: header, bytes before and behind it */
    for (i = 0U; i < 128U; i++)
    {
        buf[i / 8U] ^= (uint8)(1U << (i % 8U));
        (void)E2E_P5Check(&cfg, &rx, buf, 16U, &status);
        CHECK(status == E2E_P_STATUS_ERROR, "P5 single-bit error not detected");
        buf[i / 8U] ^= (uint8)(1U << (i % 8U));
    }

    /* 4. Another Data ID: masquerading */
    other = cfg;
    other.DataID = 0x1235U;
    (void)E2E_P5Check(&other, &rx, buf, 16U, &status);
    CHECK(status == E2E_P_STATUS_ERROR, "P5 frame with another Data ID accepted");

    /* 5. The counter wraps from 255 to 0 without an error (first frame is already sent) */
    for (i = 1U; i < 600U; i++)
    {
        buf[0] = (uint8)i;
        CHECK(E2E_P5Protect(&cfg, &tx, buf, 16U) == E_OK, "P5Protect, sequence");
        CHECK(buf[10] == (uint8)i, "P5 counter value");
        (void)E2E_P5Check(&cfg, &rx, buf, 16U, &status);
        CHECK(status == E2E_P_STATUS_OK, "P5 sequence not OK");
    }

    /* 6. One frame lost: WRONGSEQUENCE, then in step again. OKSOMELOST with tolerance */
    (void)E2E_P5Protect(&cfg, &tx, buf, 16U);
    (void)E2E_P5Protect(&cfg, &tx, buf, 16U);
    (void)E2E_P5Check(&cfg, &rx, buf, 16U, &status);
    CHECK(status == E2E_P_STATUS_WRONGSEQUENCE, "P5 lost frame not reported");
    (void)E2E_P5Protect(&cfg, &tx, buf, 16U);
    (void)E2E_P5Check(&cfg, &rx, buf, 16U, &status);
    CHECK(status == E2E_P_STATUS_OK, "P5 receiver did not re-synchronise");
    other = cfg;
    other.MaxDeltaCounter = 2U;
    (void)E2E_P5Protect(&cfg, &tx, buf, 16U);
    (void)E2E_P5Protect(&cfg, &tx, buf, 16U);
    (void)E2E_P5Check(&other, &rx, buf, 16U, &status);
    CHECK(status == E2E_P_STATUS_OKSOMELOST, "P5 tolerated loss not reported");

    /* 7. Bounds */
    CHECK(E2E_P5Protect(&cfg, &tx, buf, 8U) == E_NOT_OK, "P5Protect: length != DataLength");
    CHECK(E2E_P5Check(&cfg, &rx, buf, 3U, &status) == E_NOT_OK, "P5Check: length != DataLength");
    other = cfg;
    other.Offset = 112U; /* header would end behind the frame */
    CHECK(E2E_P5Protect(&other, &tx, buf, 16U) == E_NOT_OK, "P5Protect: header outside");
    CHECK(E2E_P5Check(&other, &rx, buf, 16U, &status) == E_NOT_OK, "P5Check: header outside");
    other.Offset = 4U;   /* not a multiple of 8 */
    CHECK(E2E_P5Protect(&other, &tx, buf, 16U) == E_NOT_OK, "P5Protect: offset not on a byte");
    CHECK(E2E_P5ProtectInit(NULL_PTR) == E_NOT_OK, "P5ProtectInit accepted NULL");
    CHECK(E2E_P5CheckInit(NULL_PTR) == E_NOT_OK, "P5CheckInit accepted NULL");

    printf("PASS: E2E Profile 5 (AUTOSAR vectors, bit errors, counter, bounds)\n");
    return PASS;
}

/*=====================================================================================
 * e2e-p22: Profile 22
 *====================================================================================*/
static int test_e2e_p22(void)
{
    /* Example vectors of AUTOSAR PRS_E2EProtocol, Profile 22: Data ID list 0x01..0x10,
     * 8 bytes, user data zero, counter 1..8 */
    static const uint8 vecCrc[8] = { 0x1BU, 0x98U, 0x31U, 0x0DU, 0x18U, 0x9BU, 0x65U, 0x08U };
    static const uint8 kat[9]    = { '1','2','3','4','5','6','7','8','9' };
    E2E_P22ConfigType cfg = { .DataIDList = { 0U }, .Offset = 0U, .DataLength = 64U,
                              .MaxDeltaCounter = E2E_P22_MAX_DELTA_COUNTER };
    E2E_P22ConfigType other;
    E2E_P22ProtectStateType tx;
    E2E_P22CheckStateType rx;
    E2E_PCheckStatusType status = E2E_P_STATUS_ERROR;
    uint8 buf[8] = { 0U };
    uint32 i;

    for (i = 0U; i < 16U; i++) { cfg.DataIDList[i] = (uint8)(i + 1U); }

    /* 1. CRC-8H2F check value, in one block and in two */
    CHECK(E2E_CRC8_H2F(kat, 9U, 0xFFU, TRUE) == 0xDFU, "CRC-8H2F check value");
    CHECK(E2E_CRC8_H2F(&kat[4], 5U, E2E_CRC8_H2F(kat, 4U, 0xFFU, TRUE), FALSE) == 0xDFU,
          "CRC-8H2F in two blocks");
    CHECK(E2E_CRC8_H2F(NULL_PTR, 1U, 0xFFU, TRUE) == 0x00U, "CRC-8H2F null input");

    /* 2. Known answers and a clean sequence */
    CHECK(E2E_P22ProtectInit(&tx) == E_OK, "P22ProtectInit");
    CHECK(E2E_P22CheckInit(&rx) == E_OK, "P22CheckInit");
    for (i = 0U; i < 8U; i++)
    {
        CHECK(E2E_P22Protect(&cfg, &tx, buf, 8U) == E_OK, "P22Protect");
        CHECK(buf[0] == vecCrc[i], "P22 example vector, CRC");
        CHECK(buf[1] == (uint8)(i + 1U), "P22 example vector, counter");
        (void)E2E_P22Check(&cfg, &rx, buf, 8U, &status);
        CHECK(status == E2E_P_STATUS_OK, "P22 sequence not OK");
    }

    /* 3. Every single-bit error is detected, including the whole payload */
    for (i = 0U; i < 64U; i++)
    {
        buf[i / 8U] ^= (uint8)(1U << (i % 8U));
        (void)E2E_P22Check(&cfg, &rx, buf, 8U, &status);
        CHECK(status == E2E_P_STATUS_ERROR, "P22 single-bit error not detected");
        buf[i / 8U] ^= (uint8)(1U << (i % 8U));
    }

    /* 4. Counter wrap 15 -> 0, user data in the high nibble stays */
    buf[1] = 0xA0U;
    for (i = 0U; i < 40U; i++)
    {
        CHECK(E2E_P22Protect(&cfg, &tx, buf, 8U) == E_OK, "P22Protect, wrap");
        CHECK((buf[1] & 0xF0U) == 0xA0U, "P22 user nibble changed");
        (void)E2E_P22Check(&cfg, &rx, buf, 8U, &status);
        CHECK(status == E2E_P_STATUS_OK, "P22 wrap not OK");
    }
    (void)E2E_P22Check(&cfg, &rx, buf, 8U, &status);
    CHECK(status == E2E_P_STATUS_REPEATED, "P22 repetition not detected");
    (void)E2E_P22Protect(&cfg, &tx, buf, 8U);
    (void)E2E_P22Protect(&cfg, &tx, buf, 8U);
    (void)E2E_P22Check(&cfg, &rx, buf, 8U, &status);
    CHECK(status == E2E_P_STATUS_WRONGSEQUENCE, "P22 lost frame not reported");

    /* 5. Header behind user data, and bounds */
    other = cfg;
    other.Offset = 32U;
    CHECK(E2E_P22Protect(&other, &tx, buf, 8U) == E_OK, "P22Protect, offset 4");
    (void)E2E_P22Check(&other, &rx, buf, 8U, &status);
    CHECK(status == E2E_P_STATUS_OK, "P22 offset 4 not OK");
    buf[0] ^= 0x10U;
    (void)E2E_P22Check(&other, &rx, buf, 8U, &status);
    CHECK(status == E2E_P_STATUS_ERROR, "P22 error before the header not detected");
    CHECK(E2E_P22Protect(&cfg, &tx, buf, 7U) == E_NOT_OK, "P22Protect: wrong length");
    CHECK(E2E_P22Check(&cfg, &rx, buf, 7U, &status) == E_NOT_OK, "P22Check: wrong length");
    CHECK(E2E_P22Protect(NULL_PTR, &tx, buf, 8U) == E_NOT_OK, "P22Protect accepted NULL");
    CHECK(E2E_P22ProtectInit(NULL_PTR) == E_NOT_OK, "P22ProtectInit accepted NULL");
    CHECK(E2E_P22CheckInit(NULL_PTR) == E_NOT_OK, "P22CheckInit accepted NULL");

    printf("PASS: E2E Profile 22 (AUTOSAR vectors, bit errors, counter, bounds)\n");
    return PASS;
}

/*=====================================================================================
 * e2e-null: defensive null-pointer rejection (regression test for EXP34-C fix)
 *====================================================================================*/
static int test_e2e_null(void)
{
    uint8 buf[8] = { 0 };
    E2E_P5ConfigType  cfg5;
    E2E_P22ConfigType cfg22;
    E2E_P5CheckStateType  rx5;
    E2E_P22CheckStateType rx22;
    E2E_PCheckStatusType  status = E2E_P_STATUS_ERROR;

    (void)memset(&cfg5,  0, sizeof(cfg5));
    (void)memset(&cfg22, 0, sizeof(cfg22));
    (void)memset(&rx5,   0, sizeof(rx5));
    (void)memset(&rx22,  0, sizeof(rx22));
    cfg5.DataLength = 64U;
    cfg22.DataLength = 64U;

    /* Status == NULL must be rejected WITHOUT dereference (would abort under ASan) */
    CHECK(E2E_P5Check(&cfg5, &rx5, buf, 8U, NULL_PTR) == E_NOT_OK,
          "P5Check accepted NULL Status");
    CHECK(E2E_P22Check(&cfg22, &rx22, buf, 8U, NULL_PTR) == E_NOT_OK,
          "P22Check accepted NULL Status");

    /* Other null params: rejected with Status = ERROR */
    CHECK(E2E_P5Check(NULL_PTR, &rx5, buf, 8U, &status) == E_NOT_OK,
          "P5Check accepted NULL Config");
    CHECK(status == E2E_P_STATUS_ERROR, "P5Check Status not ERROR on NULL Config");
    status = E2E_P_STATUS_OK;
    CHECK(E2E_P22Check(&cfg22, &rx22, NULL_PTR, 8U, &status) == E_NOT_OK,
          "P22Check accepted NULL Data");
    CHECK(status == E2E_P_STATUS_ERROR, "P22Check Status not ERROR on NULL Data");

    printf("PASS: E2E defensive null-pointer rejection\n");
    return PASS;
}

/*=====================================================================================
 * ipc: full round-trip via ProtectFrame, empty / full boundary behaviour
 *====================================================================================*/
static int test_ipc(void)
{
    IPC_FrameType frame;
    IPC_FrameType out;
    uint32 n;

    CHECK(IPC_RingBuffer_Init(IPC_CHANNEL_M7_TO_A53) == IPC_OK, "IPC Init");

    /* 1. Empty read must return IPC_E_EMPTY */
    (void)memset(&out, 0, sizeof(out));
    CHECK(IPC_RingBuffer_Read(IPC_CHANNEL_M7_TO_A53, &out) == IPC_E_EMPTY,
          "Read on empty ring != IPC_E_EMPTY");

    /* 2. Full E2E-protected round-trip must return IPC_OK and intact payload */
    (void)memset(&frame, 0, sizeof(frame));
    frame.Magic          = IPC_MAGIC_HEADER;
    frame.SequenceNumber = 1U;
    frame.PayloadLength  = 4U;
    frame.FrameType      = IPC_FRAME_SAFETY_STATUS;
    frame.Payload[0]     = 0xAAU;
    frame.Payload[3]     = 0x55U;

    CHECK(IPC_RingBuffer_ProtectFrame(IPC_CHANNEL_M7_TO_A53, &frame) == IPC_OK,
          "ProtectFrame");
    CHECK(IPC_RingBuffer_Write(IPC_CHANNEL_M7_TO_A53, &frame) == IPC_OK, "Write");

    (void)memset(&out, 0, sizeof(out));
    CHECK(IPC_RingBuffer_Read(IPC_CHANNEL_M7_TO_A53, &out) == IPC_OK,
          "Round-trip Read != IPC_OK (E2E rejected valid frame)");
    CHECK(out.Payload[0] == 0xAAU, "Payload[0] mismatch after round-trip");
    CHECK(out.Payload[3] == 0x55U, "Payload[3] mismatch after round-trip");
    CHECK(out.SequenceNumber == 1U, "SequenceNumber mismatch after round-trip");

    /* 2b. A corrupted payload is rejected, removed, and does not block the channel */
    frame.SequenceNumber = 2U;
    CHECK(IPC_RingBuffer_ProtectFrame(IPC_CHANNEL_M7_TO_A53, &frame) == IPC_OK, "Protect #2");
    frame.Payload[40] ^= 0x01U;
    CHECK(IPC_RingBuffer_Write(IPC_CHANNEL_M7_TO_A53, &frame) == IPC_OK, "Write #2");
    frame.Payload[40] ^= 0x01U;
    frame.SequenceNumber = 3U;
    CHECK(IPC_RingBuffer_ProtectFrame(IPC_CHANNEL_M7_TO_A53, &frame) == IPC_OK, "Protect #3");
    CHECK(IPC_RingBuffer_Write(IPC_CHANNEL_M7_TO_A53, &frame) == IPC_OK, "Write #3");
    frame.SequenceNumber = 4U;
    CHECK(IPC_RingBuffer_ProtectFrame(IPC_CHANNEL_M7_TO_A53, &frame) == IPC_OK, "Protect #4");
    CHECK(IPC_RingBuffer_Write(IPC_CHANNEL_M7_TO_A53, &frame) == IPC_OK, "Write #4");
    CHECK(IPC_RingBuffer_Read(IPC_CHANNEL_M7_TO_A53, &out) == IPC_E_CRC,
          "Corrupted payload accepted");
    CHECK(IPC_RingBuffer_Read(IPC_CHANNEL_M7_TO_A53, &out) == IPC_E_SEQUENCE,
          "Gap after the lost frame not reported");
    CHECK(IPC_RingBuffer_Read(IPC_CHANNEL_M7_TO_A53, &out) == IPC_OK,
          "Channel blocked after a corrupted frame");
    CHECK(out.SequenceNumber == 4U, "Wrong frame after a corrupted one");

    /* 2c. A replayed frame is reported, a frame of the other channel is rejected */
    CHECK(IPC_RingBuffer_Write(IPC_CHANNEL_M7_TO_A53, &frame) == IPC_OK, "Write replay");
    CHECK(IPC_RingBuffer_Read(IPC_CHANNEL_M7_TO_A53, &out) == IPC_E_SEQUENCE,
          "Replayed frame accepted");
    CHECK(IPC_RingBuffer_Init(IPC_CHANNEL_A53_TO_M7) == IPC_OK, "IPC Init, other channel");
    CHECK(IPC_RingBuffer_ProtectFrame(IPC_CHANNEL_A53_TO_M7, &frame) == IPC_OK, "Protect other");
    CHECK(IPC_RingBuffer_Write(IPC_CHANNEL_M7_TO_A53, &frame) == IPC_OK, "Write other");
    CHECK(IPC_RingBuffer_Read(IPC_CHANNEL_M7_TO_A53, &out) == IPC_E_CRC,
          "Frame of the other channel accepted");

    /* 2d. A frame without the magic word is rejected */
    CHECK(IPC_RingBuffer_ProtectFrame(IPC_CHANNEL_M7_TO_A53, &frame) == IPC_OK, "Protect magic");
    frame.Magic = 0U;
    CHECK(IPC_RingBuffer_Write(IPC_CHANNEL_M7_TO_A53, &frame) == IPC_OK, "Write magic");
    frame.Magic = IPC_MAGIC_HEADER;
    CHECK(IPC_RingBuffer_Read(IPC_CHANNEL_M7_TO_A53, &out) == IPC_E_CRC, "Bad magic accepted");

    /* 3. Fill to capacity (free-running indices → SIZE slots usable);
          next Write must return IPC_E_FULL */
    CHECK(IPC_RingBuffer_Init(IPC_CHANNEL_M7_TO_A53) == IPC_OK, "Re-Init");
    for (n = 0U; n < IPC_RING_BUFFER_SIZE; n++)
    {
        frame.SequenceNumber = n;
        CHECK(IPC_RingBuffer_ProtectFrame(IPC_CHANNEL_M7_TO_A53, &frame) == IPC_OK,
              "ProtectFrame (fill)");
        CHECK(IPC_RingBuffer_Write(IPC_CHANNEL_M7_TO_A53, &frame) == IPC_OK,
              "Write (fill)");
    }
    CHECK(IPC_RingBuffer_Write(IPC_CHANNEL_M7_TO_A53, &frame) == IPC_E_FULL,
          "Write on full ring != IPC_E_FULL");
    CHECK(IPC_RingBuffer_GetCount(IPC_CHANNEL_M7_TO_A53) ==
          IPC_RING_BUFFER_SIZE, "GetCount after fill");

    /* 4. Invalid parameters */
    CHECK(IPC_RingBuffer_Init(99U) == IPC_E_PARAM, "Init accepted bad channel");
    CHECK(IPC_RingBuffer_Write(0U, NULL_PTR) == IPC_E_PARAM,
          "Write accepted NULL frame");

    printf("PASS: IPC RingBuffer (round-trip, corruption, replay, empty, full, params)\n");
    return PASS;
}

/*=====================================================================================
 * asild: ASIL D bitwise redundancy macros
 *====================================================================================*/
static ASIL_D_REDUNDANT_VAR(uint32, AsilTestVar);

static int test_asild(void)
{
    /* 1. Consistent pair must pass the check */
    ASIL_D_SET(AsilTestVar, 0xDEADBEEFUL);
    CHECK(ASIL_D_CHECK(AsilTestVar), "ASIL_D_CHECK failed on consistent pair");
    CHECK(AsilTestVar == 0xDEADBEEFUL, "ASIL_D_SET did not store value");

    /* 2. Simulated single-bit upset in primary must be detected */
    AsilTestVar ^= 0x00000400UL;
    CHECK(!ASIL_D_CHECK(AsilTestVar), "Single-bit upset (primary) NOT detected");

    /* 3. Simulated single-bit upset in inverse copy must be detected */
    ASIL_D_SET(AsilTestVar, 0x12345678UL);
    AsilTestVar_inv ^= 0x00010000UL;
    CHECK(!ASIL_D_CHECK(AsilTestVar), "Single-bit upset (inverse) NOT detected");

    printf("PASS: ASIL D bitwise redundancy macros\n");
    return PASS;
}

/*=====================================================================================
 * wdgm: alive supervision OK, starvation FAILED, deadline EXPIRED
 *  Entity config (WdgM.c): SA/VD/SSM expect 3 indications per 10ms window,
 *  IPC expects 2 (+1 margin). WdgM_MainFunction advances the tick by 5ms per call.
 *====================================================================================*/
static void wdgm_feed_all_entities(void)
{
    (void)WdgM_CheckpointReached(WDGM_SE_SAFETY_ARBITRATOR, WDGM_CP_SA_ENTRY);
    (void)WdgM_CheckpointReached(WDGM_SE_SAFETY_ARBITRATOR, WDGM_CP_SA_ENVELOPE_CHECK);
    (void)WdgM_CheckpointReached(WDGM_SE_SAFETY_ARBITRATOR, WDGM_CP_SA_EXIT);
    (void)WdgM_CheckpointReached(WDGM_SE_VEHICLE_DYNAMICS,  WDGM_CP_VD_ENTRY);
    (void)WdgM_CheckpointReached(WDGM_SE_VEHICLE_DYNAMICS,  WDGM_CP_VD_SENSOR_FUSION);
    (void)WdgM_CheckpointReached(WDGM_SE_VEHICLE_DYNAMICS,  WDGM_CP_VD_EXIT);
    (void)WdgM_CheckpointReached(WDGM_SE_SAFE_STATE_MGR,    WDGM_CP_SSM_ENTRY);
    (void)WdgM_CheckpointReached(WDGM_SE_SAFE_STATE_MGR,    WDGM_CP_SSM_INTERPOLATION);
    (void)WdgM_CheckpointReached(WDGM_SE_SAFE_STATE_MGR,    WDGM_CP_SSM_EXIT);
    (void)WdgM_CheckpointReached(WDGM_SE_IPC_HANDLER,       WDGM_CP_IPC_RX);
    (void)WdgM_CheckpointReached(WDGM_SE_IPC_HANDLER,       WDGM_CP_IPC_TX);
}

static int test_wdgm(void)
{
    WdgM_GlobalStatusType g = WDGM_GLOBAL_STATUS_FAILED;
    WdgM_LocalStatusType  l = WDGM_LOCAL_STATUS_FAILED;
    int window;

    /* 1. Healthy operation: feed expected indications → OK after 2 windows */
    CHECK(WdgM_Init() == E_OK, "WdgM_Init");
    for (window = 0; window < 2; window++)
    {
        wdgm_feed_all_entities();
        WdgM_MainFunction();           /* +5ms  */
        WdgM_MainFunction();           /* +10ms → window evaluation */
    }
    CHECK(WdgM_GetGlobalStatus(&g) == E_OK, "GetGlobalStatus");
    CHECK(g == WDGM_GLOBAL_STATUS_OK, "Global status != OK under healthy feeding");

    /* 2. Starvation: no checkpoints for one window → entity + global FAILED */
    WdgM_MainFunction();
    WdgM_MainFunction();
    CHECK(WdgM_GetLocalStatus(WDGM_SE_SAFETY_ARBITRATOR, &l) == E_OK,
          "GetLocalStatus");
    CHECK(l == WDGM_LOCAL_STATUS_FAILED, "Starved entity not FAILED");
    (void)WdgM_GetGlobalStatus(&g);
    CHECK(g == WDGM_GLOBAL_STATUS_FAILED, "Global not FAILED on starvation");

    /* 3. Deadline supervision: ENTRY → 10ms elapses (> 8ms limit) → EXIT = EXPIRED */
    CHECK(WdgM_Init() == E_OK, "WdgM re-Init");
    (void)WdgM_CheckpointReached(WDGM_SE_SAFETY_ARBITRATOR, WDGM_CP_SA_ENTRY);
    Test_TickMs += 9U;                 /* 9ms > DeadlineLimit 8ms */
    (void)WdgM_CheckpointReached(WDGM_SE_SAFETY_ARBITRATOR, WDGM_CP_SA_EXIT);
    CHECK(WdgM_GetLocalStatus(WDGM_SE_SAFETY_ARBITRATOR, &l) == E_OK,
          "GetLocalStatus (deadline)");
    CHECK(l == WDGM_LOCAL_STATUS_EXPIRED, "Deadline overrun not EXPIRED");

    /* 3b. EXPIRED is final: good windows afterwards do not hide the missed deadline */
    for (window = 0; window < 3; window++)
    {
        wdgm_feed_all_entities();
        WdgM_MainFunction();
        WdgM_MainFunction();
    }
    (void)WdgM_GetLocalStatus(WDGM_SE_SAFETY_ARBITRATOR, &l);
    CHECK(l == WDGM_LOCAL_STATUS_EXPIRED, "Missed deadline hidden by alive supervision");
    (void)WdgM_GetGlobalStatus(&g);
    CHECK(g == WDGM_GLOBAL_STATUS_FAILED, "Global status OK after a missed deadline");

    /* 4. Unknown entity rejected */
    CHECK(WdgM_CheckpointReached(0x7777U, WDGM_CP_SA_ENTRY) == E_NOT_OK,
          "Unknown SEID accepted");

    printf("PASS: WdgM (alive OK, starvation FAILED, deadline EXPIRED)\n");
    return PASS;
}

/*=====================================================================================
 * dem: debounce confirmation, UDS status bits (ISO 14229-1), invalid rejection
 *====================================================================================*/
static int test_dem(void)
{
    uint8 uds = 0U;

    /* 1. PREFAILED below threshold: pendingDTC set, confirmedDTC clear */
    CHECK(Dem_SetEventStatus(DEM_EVENT_IPC_E2E_ERROR,
                             DEM_EVENT_STATUS_PREFAILED) == E_OK, "PREFAILED #1");
    CHECK(Dem_GetEventUdsStatus(DEM_EVENT_IPC_E2E_ERROR, &uds) == E_OK,
          "GetEventUdsStatus");
    CHECK((uds & 0x04U) != 0U, "pendingDTC not set after first PREFAILED");
    CHECK((uds & 0x08U) == 0U, "confirmedDTC set too early");

    /* 2. Second PREFAILED reaches DEM_FAULT_CONFIRM_THRESHOLD → confirmed */
    CHECK(Dem_SetEventStatus(DEM_EVENT_IPC_E2E_ERROR,
                             DEM_EVENT_STATUS_PREFAILED) == E_OK, "PREFAILED #2");
    (void)Dem_GetEventUdsStatus(DEM_EVENT_IPC_E2E_ERROR, &uds);
    CHECK((uds & 0x08U) != 0U, "confirmedDTC not set at debounce threshold");
    CHECK((uds & 0x01U) != 0U, "testFailed not set at debounce threshold");

    /* 3. Direct FAILED on another event → immediately confirmed */
    CHECK(Dem_ReportErrorStatus(DEM_EVENT_SAFETY_ENVELOPE_VIOLATED,
                                DEM_EVENT_STATUS_FAILED) == E_OK, "FAILED report");
    (void)Dem_GetEventUdsStatus(DEM_EVENT_SAFETY_ENVELOPE_VIOLATED, &uds);
    CHECK((uds & 0x09U) == 0x09U, "TF+CDTC not set on direct FAILED");

    /* 4. Invalid event status must be rejected (regression for retVal bug) */
    CHECK(Dem_SetEventStatus(DEM_EVENT_IPC_E2E_ERROR, 0xEEU) == E_NOT_OK,
          "Invalid EventStatus accepted");

    /* 5. Unknown EventId must be rejected */
    CHECK(Dem_SetEventStatus(0x9999U, DEM_EVENT_STATUS_FAILED) == E_NOT_OK,
          "Unknown EventId accepted");
    CHECK(Dem_GetEventUdsStatus(0x9999U, &uds) == E_NOT_OK,
          "Unknown EventId accepted by getter");
    CHECK(Dem_GetEventUdsStatus(DEM_EVENT_IPC_E2E_ERROR, NULL_PTR) == E_NOT_OK,
          "NULL UdsStatus accepted");

    printf("PASS: DEM (debounce, UDS bits, parameter rejection)\n");
    return PASS;
}

/*=====================================================================================
 * sbst: RAM March C- self-test logic (parameter checks + clean-RAM pass)
 *====================================================================================*/
static int test_sbst(void)
{
    static volatile uint32 region[32];
    uint32 i;

    /* 1. March C- over healthy RAM must pass and leave the region zeroed */
    for (i = 0U; i < 32U; i++) { region[i] = 0xA5A5A5A5UL; }
    CHECK(Sbst_RamMarchC(region, 32U) == SBST_OK, "March C- failed on healthy RAM");
    for (i = 0U; i < 32U; i++)
    {
        CHECK(region[i] == 0U, "March C- did not leave region zeroed");
    }

    /* 2. Parameter validation */
    CHECK(Sbst_RamMarchC(NULL_PTR, 32U) == SBST_E_PARAM, "NULL buffer accepted");
    CHECK(Sbst_RamMarchC(region, 0U) == SBST_E_PARAM, "Zero length accepted");

    /* 3. Full host-mode Sbst_Run (target-only checks compiled out) */
    CHECK(Sbst_Run() == SBST_OK, "Sbst_Run failed on host");

    printf("PASS: SBST RAM March C- (healthy pass, param rejection)\n");
    return PASS;
}

/*=====================================================================================
 * Helpers for the 10ms safety chain
 *====================================================================================*/
#define WHEEL_RPS(v_mps)  ((v_mps) / VD_WHEEL_RADIUS_M)

static void set_sensors(float32 speed_mps, float32 ay_mps2)
{
    VD_RawSensorsType raw = { 0 };

    raw.WheelFL_rps = WHEEL_RPS(speed_mps);
    raw.WheelFR_rps = WHEEL_RPS(speed_mps);
    raw.WheelRL_rps = WHEEL_RPS(speed_mps);
    raw.WheelRR_rps = WHEEL_RPS(speed_mps);
    raw.LateralAccel_mps2 = ay_mps2;
    VD_SetRawSensors(&raw);
}

static Rte_SafetyArbitratorOutputType run_chain(float32 steer, float32 accel, float32 yaw)
{
    Rte_AiCommandType              cmd = { 0 };
    Rte_SafetyArbitratorOutputType out = { 0 };

    cmd.RequestedSteerAngle_deg    = steer;
    cmd.RequestedAcceleration_mps2 = accel;
    cmd.RequestedYawRate_radps     = yaw;
    Rte_UpdateAiCommandFromIpc(&cmd);

    (void)WdgM_CheckpointReached(WDGM_SE_IPC_HANDLER, WDGM_CP_IPC_RX);
    (void)WdgM_CheckpointReached(WDGM_SE_IPC_HANDLER, WDGM_CP_IPC_TX);
    Rte_Runnable_VehicleDynamics_10ms();
    Rte_Runnable_SafetyArbitrator_10ms();
    (void)Rte_IRead_SafetyArbitrator_ArbitrationResult(&out);
    Rte_Runnable_SafeStateMgr_10ms();
    WdgM_MainFunction();
    WdgM_MainFunction();

    return out;
}

static void init_chain(float32 speed_mps, float32 ay_mps2)
{
    (void)WdgM_Init();
    (void)Rte_Switch_SafetyMode(RTE_MODE_SAFETY_NORMAL);
    Rte_Runnable_SafetyArbitrator_Init();
    VD_Init();
    Rte_Runnable_SafeStateMgr_Init();
    set_sensors(speed_mps, ay_mps2);
}

/*=====================================================================================
 * arbitrator: envelope, debounce clamp, NaN rejection, supervision of the whole chain
 *====================================================================================*/
static int test_arbitrator(void)
{
    Rte_SafetyArbitratorOutputType out;
    WdgM_GlobalStatusType g = WDGM_GLOBAL_STATUS_FAILED;
    static const float32 bad[3] = { NAN, INFINITY, -INFINITY };
    uint8 uds = 0U;
    uint32 i;
    float32 limit;

    /* 1. A plausible command passes, and alive supervision is satisfied in IDLE */
    init_chain(10.0f, 6.0f);
    for (i = 0U; i < 5U; i++)
    {
        out = run_chain(3.0f, 1.0f, 0.1f);
        CHECK(out.SafeStateActive == FALSE, "Plausible command rejected");
        CHECK(out.CommandedSteerAngle_deg == 3.0f, "Plausible steering changed");
        CHECK(out.CommandedAcceleration_mps2 == 1.0f, "Plausible acceleration changed");
        CHECK(WdgM_GetGlobalStatus(&g) == E_OK, "GetGlobalStatus");
        CHECK(g == WDGM_GLOBAL_STATUS_OK, "Supervision failed in normal operation");
    }

    /* 2. Steering outside the envelope: limited in the first cycle, safe state in the
     *    second. mu <= 0.8, so ay_max <= 0.8 * g * 0.7 and the limit is below 9 deg. */
    limit = atanf(0.8f * 9.81f * 0.70f * 2.85f / 100.0f) * 57.29578f;
    out = run_chain(30.0f, 0.0f, 0.0f);
    CHECK(out.SafeStateActive == FALSE, "Debounce skipped");
    CHECK(out.CommandedSteerAngle_deg <= limit, "Steering outside the envelope passed on");
    out = run_chain(30.0f, 0.0f, 0.0f);
    CHECK(out.SafeStateActive == TRUE, "Envelope violation did not enter the safe state");
    CHECK(out.CommandedAcceleration_mps2 == 0.0f, "Acceleration not zero on rejection");
    CHECK(Rte_Mode_SafetyMode() == RTE_MODE_SAFETY_SAFE_STATE, "Mode is not SAFE_STATE");

    /* 3. The safe state brakes, stays active for good commands, and supervision holds */
    for (i = 0U; i < 60U; i++) { out = run_chain(0.0f, 0.0f, 0.0f); }
    CHECK(out.SafeStateActive == TRUE, "Safe state left without a release");
    (void)Rte_IRead_SafetyArbitrator_ArbitrationResult(&out);
    CHECK(out.CommandedAcceleration_mps2 < 0.0f, "Safe state does not brake");
    CHECK(out.CommandedSteerAngle_deg == 0.0f, "Steering not returned to zero");
    set_sensors(0.0f, 0.0f);
    for (i = 0U; i < 5U; i++) { (void)run_chain(0.0f, 0.0f, 0.0f); }
    (void)WdgM_GetGlobalStatus(&g);
    CHECK(g == WDGM_GLOBAL_STATUS_OK, "Supervision failed in the safe state");

    /* 4. NaN and infinity compare false with every limit and must be rejected */
    for (i = 0U; i < 3U; i++)
    {
        init_chain(10.0f, 6.0f);
        out = run_chain(bad[i], 0.0f, 0.0f);
        CHECK(out.SafeStateActive == TRUE, "Non-finite steering accepted");
        CHECK(isfinite(out.CommandedSteerAngle_deg) != 0, "Non-finite steering passed on");
        init_chain(10.0f, 6.0f);
        out = run_chain(0.0f, bad[i], 0.0f);
        CHECK(out.SafeStateActive == TRUE, "Non-finite acceleration accepted");
        CHECK(isfinite(out.CommandedAcceleration_mps2) != 0, "Non-finite acceleration passed on");
        init_chain(10.0f, 6.0f);
        out = run_chain(0.0f, 0.0f, bad[i]);
        CHECK(out.SafeStateActive == TRUE, "Non-finite yaw rate accepted");
    }

    /* 5. Static bounds and yaw envelope */
    init_chain(10.0f, 6.0f);
    CHECK(run_chain(0.0f, 4.5f, 0.0f).SafeStateActive == TRUE, "Acceleration above limit");
    init_chain(10.0f, 6.0f);
    CHECK(run_chain(0.0f, -12.5f, 0.0f).SafeStateActive == TRUE, "Deceleration above limit");
    init_chain(10.0f, 6.0f);
    CHECK(run_chain(0.0f, 0.0f, 1.0f).SafeStateActive == TRUE, "Yaw rate above envelope");
    init_chain(0.0f, 0.0f);
    CHECK(run_chain(541.0f, 0.0f, 0.0f).SafeStateActive == TRUE, "Steering above hard limit");
    init_chain(0.0f, 0.0f);
    CHECK(run_chain(400.0f, 0.0f, 0.0f).SafeStateActive == FALSE, "Parking steering rejected");

    /* 6. The timeout counts from the entry into the safe state, not from the start */
    init_chain(10.0f, 6.0f);
    for (i = 0U; i < 150U; i++) { Rte_Runnable_SafetyArbitrator_Diag_100ms(); }
    CHECK(run_chain(0.0f, 0.0f, 1.0f).SafeStateActive == TRUE, "No safe state");
    Rte_Runnable_SafetyArbitrator_Diag_100ms();
    CHECK(Dem_GetEventUdsStatus(DEM_EVENT_SAFE_STATE_TIMEOUT, &uds) == E_OK, "UDS status");
    CHECK((uds & 0x01U) == 0U, "Safe state timeout reported at the entry");
    for (i = 0U; i < 101U; i++) { Rte_Runnable_SafetyArbitrator_Diag_100ms(); }
    (void)Dem_GetEventUdsStatus(DEM_EVENT_SAFE_STATE_TIMEOUT, &uds);
    CHECK((uds & 0x01U) != 0U, "Safe state timeout not reported after 10s");

    /* 7. No smallest angle: at 30 m/s and on ice the permitted angle needs no more
     *    lateral acceleration than the friction of black ice with its margin */
    init_chain(30.0f, 0.0f);
    for (i = 0U; i < 400U; i++) { (void)run_chain(0.0f, 0.0f, 0.0f); }
    out = run_chain(2.0f, 0.0f, 0.0f);
    CHECK(out.SafeStateActive == FALSE, "Debounce skipped at high speed");
    CHECK((tanf(out.CommandedSteerAngle_deg / 57.29578f) * 900.0f / 2.85f) <= (0.1f * 9.81f * 0.70f * 1.001f),
          "Angle above the friction limit at high speed");
    CHECK(out.CommandedSteerAngle_deg > 0.1f, "No steering at all");
    init_chain(30.0f, 0.0f);
    for (i = 0U; i < 400U; i++) { (void)run_chain(0.0f, 0.0f, 0.0f); }
    CHECK(run_chain(0.0f, 0.0f, 0.05f).SafeStateActive == TRUE, "Yaw rate above the friction limit");

    /* 8. A rejected command holds the last permitted angle, and the safe state manager
     *    returns it to zero without a step */
    init_chain(10.0f, 6.0f);
    (void)run_chain(3.0f, 0.0f, 0.0f);
    out = run_chain(3.0f, 0.0f, 1.0f);
    CHECK(out.CommandedSteerAngle_deg == 3.0f, "Angle not held on rejection");
    limit = 3.0f;
    for (i = 0U; i < 60U; i++)
    {
        (void)run_chain(3.0f, 0.0f, 1.0f);
        (void)Rte_IRead_SafetyArbitrator_ArbitrationResult(&out);
        CHECK(out.CommandedSteerAngle_deg <= limit, "Steering not monotonic in the safe state");
        CHECK((limit - out.CommandedSteerAngle_deg) < 0.1f, "Step in the steering return");
        limit = out.CommandedSteerAngle_deg;
    }
    CHECK(limit == 0.0f, "Steering not at zero after the return");

    /* 9. After an external release, plausible commands pass again */
    init_chain(10.0f, 6.0f);
    CHECK(run_chain(0.0f, 0.0f, 1.0f).SafeStateActive == TRUE, "No safe state");
    (void)Rte_Switch_SafetyMode(RTE_MODE_SAFETY_NORMAL);
    out = run_chain(1.0f, 0.5f, 0.0f);
    CHECK(out.CommandedAcceleration_mps2 == 0.0f, "Acceleration in the release cycle");
    for (i = 0U; i < 4U; i++) { out = run_chain(1.0f, 0.5f, 0.0f); }
    CHECK(out.SafeStateActive == FALSE, "Safe state not released");
    CHECK(out.CommandedSteerAngle_deg == 1.0f, "Command not passed after the release");

    printf("PASS: Safety arbitrator (envelope, debounce, NaN, supervision)\n");
    return PASS;
}

/*=====================================================================================
 * dynamics: sensor input port, redundancy, yaw plausibility
 *====================================================================================*/
static int test_dynamics(void)
{
    VD_RawSensorsType            raw = { 0 };
    Rte_VehicleDynamicsStateType st  = { 0 };
    uint32 i;

    /* 1. Without a sensor sample the sensors are not valid */
    VD_Init();
    Rte_Runnable_VehicleDynamics_10ms();
    (void)Rte_Read_SafetyArbitrator_VehicleDynamics_Data(&st);
    CHECK(st.SensorRedundancyOk == FALSE, "Valid without a sensor sample");

    /* 2. Speed and friction utilisation from a good sample */
    VD_Init();
    set_sensors(20.0f, 4.905f);
    for (i = 0U; i < 400U; i++) { Rte_Runnable_VehicleDynamics_10ms(); }
    (void)Rte_Read_SafetyArbitrator_VehicleDynamics_Data(&st);
    CHECK(st.SensorRedundancyOk == TRUE, "Good sensors reported as faulty");
    CHECK(fabsf(st.VehicleSpeed_mps - 20.0f) < 0.01f, "Speed");
    CHECK(fabsf(st.RoadMuEstimate - 0.5f) < 0.01f, "Friction utilisation (0.5 g)");

    /* 3. A non-finite value marks the sensors invalid and is not taken over */
    raw.WheelFL_rps = NAN;
    VD_SetRawSensors(&raw);
    VD_SetRawSensors(NULL_PTR);
    Rte_Runnable_VehicleDynamics_10ms();
    (void)Rte_Read_SafetyArbitrator_VehicleDynamics_Data(&st);
    CHECK(st.SensorRedundancyOk == FALSE, "Non-finite sensor value accepted");
    CHECK(isfinite(st.VehicleSpeed_mps) != 0, "Non-finite speed published");

    /* 4. Left/right difference on a straight road: fault after 3 cycles, and it stays,
     *    also beyond 256 cycles (the counter must not wrap) */
    VD_Init();
    raw.WheelFL_rps = 30.0f; raw.WheelRL_rps = 30.0f;
    raw.WheelFR_rps = 33.0f; raw.WheelRR_rps = 33.0f;
    raw.YawRate_radps = 0.6f; /* agrees with the wheel speeds */
    VD_SetRawSensors(&raw);
    for (i = 0U; i < 600U; i++)
    {
        Rte_Runnable_VehicleDynamics_10ms();
        (void)Rte_Read_SafetyArbitrator_VehicleDynamics_Data(&st);
        CHECK((st.SensorRedundancyOk == TRUE) == (i < 2U), "Wheel speed difference");
    }

    /* 5. Yaw rate that does not fit the wheel speeds: fault after 5 cycles */
    VD_Init();
    set_sensors(10.0f, 0.0f);
    raw = (VD_RawSensorsType){ 0 };
    raw.WheelFL_rps = WHEEL_RPS(10.0f); raw.WheelRL_rps = WHEEL_RPS(10.0f);
    raw.WheelFR_rps = WHEEL_RPS(10.0f); raw.WheelRR_rps = WHEEL_RPS(10.0f);
    raw.YawRate_radps = 1.0f;
    VD_SetRawSensors(&raw);
    for (i = 0U; i < 600U; i++)
    {
        Rte_Runnable_VehicleDynamics_10ms();
        (void)Rte_Read_SafetyArbitrator_VehicleDynamics_Data(&st);
        CHECK((st.SensorRedundancyOk == TRUE) == (i < 4U), "Yaw rate plausibility");
    }

    /* 6. Friction: an estimate above the friction in use counts for 100 ms, values outside
     *    the range are refused, and an estimate below the friction in use has no effect */
    VD_Init();
    set_sensors(20.0f, 1.962f);
    for (i = 0U; i < 400U; i++) { Rte_Runnable_VehicleDynamics_10ms(); }
    CHECK(VD_SetRoadFriction(0.7f) == E_OK, "Friction estimate refused");
    CHECK(VD_SetRoadFriction(NAN) == E_NOT_OK, "NaN accepted as friction");
    CHECK(VD_SetRoadFriction(0.0f) == E_NOT_OK, "Zero friction accepted");
    CHECK(VD_SetRoadFriction(1.01f) == E_NOT_OK, "Friction above 1 accepted");
    for (i = 0U; i < 12U; i++)
    {
        Rte_Runnable_VehicleDynamics_10ms();
        (void)Rte_Read_SafetyArbitrator_VehicleDynamics_Data(&st);
        CHECK(fabsf(st.RoadMuEstimate - ((i < 10U) ? 0.7f : 0.2f)) < 0.01f, "Age of the friction estimate");
    }
    CHECK(VD_SetRoadFriction(0.1f) == E_OK, "Low friction estimate refused");
    Rte_Runnable_VehicleDynamics_10ms();
    (void)Rte_Read_SafetyArbitrator_VehicleDynamics_Data(&st);
    CHECK(fabsf(st.RoadMuEstimate - 0.2f) < 0.01f, "Estimate below the friction in use");

    printf("PASS: Vehicle dynamics (sensor port, redundancy, plausibility, friction)\n");
    return PASS;
}

/*=====================================================================================
 * trace: no test. Writes the values of the figures in docs/img as CSV files; see
 *        tools/plot_results.py
 *====================================================================================*/
static FILE *open_trace(const char *dir, const char *name)
{
    char  path[512];
    FILE *file = NULL;

    if (snprintf(path, sizeof(path), "%s/%s", dir, name) < (int)sizeof(path))
    {
        file = fopen(path, "w");
    }
    return file;
}

static int write_traces(const char *dir)
{
    static const float32 friction[3] = { 0.8f, 0.4f, 0.1f };
    Rte_SafetyArbitratorOutputType out;
    FILE  *file;
    uint32 i;
    uint32 k;

    /* 1. Largest steering angle that the arbitrator passes on, over speed and friction */
    file = open_trace(dir, "envelope.csv");
    if (file == NULL) { return FAIL; }
    fprintf(file, "friction,speed_mps,angle_deg\n");
    for (k = 0U; k < 3U; k++)
    {
        for (i = 10U; i <= 80U; i++)
        {
            init_chain((float32)i * 0.5f, 0.0f);
            for (uint32 settle = 0U; settle < 400U; settle++)
            {
                (void)VD_SetRoadFriction(friction[k]);
                (void)run_chain(0.0f, 0.0f, 0.0f);
            }
            out = run_chain(100.0f, 0.0f, 0.0f);
            fprintf(file, "%.1f,%.1f,%.4f\n", (double)friction[k], (double)i * 0.5,
                    (double)out.CommandedSteerAngle_deg);
        }
    }
    (void)fclose(file);

    /* 2. A steering request that jumps from 2 to 12 deg at 15 m/s, friction 0.8 */
    file = open_trace(dir, "response.csv");
    if (file == NULL) { return FAIL; }
    fprintf(file, "time_ms,requested_deg,passed_on_deg,acceleration_mps2\n");
    init_chain(15.0f, 0.0f);
    for (i = 0U; i < 100U; i++)
    {
        const float32 request = (i < 20U) ? 2.0f : 12.0f;

        (void)VD_SetRoadFriction(0.8f);
        (void)run_chain(request, 0.0f, 0.0f);
        (void)Rte_IRead_SafetyArbitrator_ArbitrationResult(&out);
        fprintf(file, "%u,%.1f,%.4f,%.4f\n", (unsigned)(i * 10U), (double)request,
                (double)out.CommandedSteerAngle_deg, (double)out.CommandedAcceleration_mps2);
    }
    (void)fclose(file);
    return PASS;
}

/*=====================================================================================
 * ota: trial boot, commit count, rollback
 *====================================================================================*/
static int test_ota(void)
{
    uint32 boot;

    /* 1. Unsigned bank B is never started */
    Test_OtaSigned = FALSE;
    OTA_RollbackStateMachine_Run();
    CHECK(OTA_GetCurrentBankStatus() == OTA_STATE_BANK_A_ACTIVE, "Unsigned image not refused");
    CHECK(Test_OtaResets == 0U, "Reset for an unsigned image");

    /* 2. Signed bank B: reset into B, commit only at the 25th boot */
    Test_OtaSigned = TRUE;
    OTA_RequestTrialBoot();
    OTA_RollbackStateMachine_Run();
    CHECK(Test_OtaBank == OTA_BANK_B, "Bank B not selected");
    CHECK(Test_OtaResets == 1U, "No reset into bank B");
    for (boot = 1U; boot <= OTA_COMMIT_THRESHOLD; boot++)
    {
        CHECK(OTA_GetCurrentBankStatus() == OTA_STATE_BANK_B_RUNNING, "Committed too early");
        OTA_RollbackStateMachine_Run();
    }
    CHECK(OTA_GetCurrentBankStatus() == OTA_STATE_BANK_B_COMMITTED, "Not committed");
    CHECK(Test_OtaBank == OTA_BANK_B, "Left bank B");

    /* 3. Watchdog reset during the trial: back to bank A, and bank B stays locked */
    OTA_RequestTrialBoot();
    OTA_RollbackStateMachine_Run();
    OTA_RollbackStateMachine_Run();
    Test_OtaWatchdog = TRUE;
    Test_OtaResets   = 0U;
    OTA_RollbackStateMachine_Run();
    CHECK(Test_OtaBank == OTA_BANK_A, "No rollback after a watchdog reset");
    CHECK(Test_OtaResets == 1U, "No reset into bank A");
    CHECK(OTA_GetCurrentBankStatus() == OTA_STATE_BANK_B_LOCKED, "Bank B not locked");
    OTA_RollbackStateMachine_Run();
    CHECK(Test_OtaBank == OTA_BANK_A, "Locked bank started again");

    /* 4. Invalid retained memory: bank A */
    Test_OtaNv[1] = 0x5A5A5A5AUL;
    OTA_RollbackStateMachine_Run();
    CHECK(OTA_GetCurrentBankStatus() == OTA_STATE_BANK_A_ACTIVE, "Invalid state accepted");

    printf("PASS: OTA trial boot, commit count, rollback\n");
    return PASS;
}

/*=====================================================================================
 * idps: SOME/IP firewall
 *====================================================================================*/
static uint32 make_someip(uint8 *pkt, uint16 service, uint32 payload)
{
    const uint32 length = payload + 8U;

    (void)memset(pkt, 0, 16U + payload);
    pkt[0]  = (uint8)(service >> 8U);
    pkt[1]  = (uint8)(service & 0xFFU);
    pkt[4]  = (uint8)(length >> 24U);
    pkt[5]  = (uint8)(length >> 16U);
    pkt[6]  = (uint8)(length >> 8U);
    pkt[7]  = (uint8)(length & 0xFFU);
    pkt[12] = 0x01U; /* protocol version */
    return 16U + payload;
}

static int test_idps(void)
{
    uint8         pkt[64];
    IPC_FrameType out;
    uint32        len;
    uint32        i;
    uint32        pass = 0U;
    uint32        drop = 0U;

    CHECK(IDPS_Init() == 0, "IDPS_Init");
    CHECK(IPC_RingBuffer_Init(IPC_CHANNEL_A53_TO_M7) == IPC_OK, "IPC Init");
    Test_MacResult = CRYPTO_E_OK;

    /* 1. Allow-list with the service ID in network byte order */
    len = make_someip(pkt, 0x1234U, 8U);
    CHECK(IDPS_ProcessPacket(0x0A000001U, pkt, len), "Allowed service dropped");
    len = make_someip(pkt, 0x3412U, 8U);
    CHECK(!IDPS_ProcessPacket(0x0A000001U, pkt, len), "Unknown service forwarded");

    /* 2. Malformed: short, wrong version, trailing second message, no source */
    len = make_someip(pkt, 0x1234U, 8U);
    CHECK(!IDPS_ProcessPacket(0x0A000001U, pkt, 15U), "Short packet forwarded");
    CHECK(!IDPS_ProcessPacket(0x0A000001U, pkt, len + 16U), "Trailing data forwarded");
    CHECK(!IDPS_ProcessPacket(0U, pkt, len), "Source 0 forwarded");
    CHECK(!IDPS_ProcessPacket(0x0A000001U, NULL, len), "NULL forwarded");
    pkt[12] = 0x02U;
    CHECK(!IDPS_ProcessPacket(0x0A000001U, pkt, len), "Wrong protocol version forwarded");

    /* 3. AI commands need a MAC: valid, wrong, missing */
    len = make_someip(pkt, 0x1235U, 24U);
    CHECK(IDPS_ProcessPacket(0x0A000002U, pkt, len), "Valid MAC dropped");
    Test_MacResult = CRYPTO_E_AUTH_FAILED;
    CHECK(!IDPS_ProcessPacket(0x0A000002U, pkt, len), "Wrong MAC forwarded");
    Test_MacResult = CRYPTO_E_TIMEOUT;
    CHECK(!IDPS_ProcessPacket(0x0A000002U, pkt, len), "Forwarded without a MAC result");
    Test_MacResult = CRYPTO_E_OK;
    len = make_someip(pkt, 0x1235U, 8U);
    CHECK(!IDPS_ProcessPacket(0x0A000002U, pkt, len), "Command too short for a MAC forwarded");
    len = make_someip(pkt, 0x1235U, 0U);
    CHECK(!IDPS_ProcessPacket(0x0A000002U, pkt, len), "Empty command forwarded");

    /* 4. Rate limit, and the diagnostic frame passes the check on the safety core */
    len = make_someip(pkt, 0x1236U, 8U);
    for (i = 0U; i < 40U; i++) { (void)IDPS_ProcessPacket(0x0A000003U, pkt, len); }
    IDPS_GetStats(&pass, &drop);
    CHECK(drop > 0U, "Rate limit without effect");
    CHECK(IPC_RingBuffer_Read(IPC_CHANNEL_A53_TO_M7, &out) == IPC_OK,
          "Diagnostic frame rejected by the receiver");
    CHECK(out.FrameType == IPC_FRAME_DIAG_EVENT, "Diagnostic frame type");
    CHECK((out.Payload[0] == 0x0AU) && (out.Payload[3] == 0x03U), "Diagnostic source address");

    printf("PASS: IDPS firewall (byte order, MAC, length, rate limit)\n");
    return PASS;
}

/*=====================================================================================
 * Test dispatcher
 *====================================================================================*/
int main(int argc, char *argv[])
{
    if (argc < 2)
    {
        printf("Usage: unit_tests --crc-kat|--e2e-p5|--e2e-p22|--e2e-null|"
               "--ipc|--asild|--wdgm|--dem|--sbst|--arbitrator|--dynamics|--ota|--idps\n"
               "       unit_tests --trace <directory>\n");
        return FAIL;
    }
    if (strcmp(argv[1], "--crc-kat")  == 0) { return test_crc_kat();  }
    if (strcmp(argv[1], "--e2e-p5")   == 0) { return test_e2e_p5();   }
    if (strcmp(argv[1], "--e2e-p22")  == 0) { return test_e2e_p22();  }
    if (strcmp(argv[1], "--e2e-null") == 0) { return test_e2e_null(); }
    if (strcmp(argv[1], "--ipc")      == 0) { return test_ipc();      }
    if (strcmp(argv[1], "--asild")    == 0) { return test_asild();    }
    if (strcmp(argv[1], "--wdgm")     == 0) { return test_wdgm();     }
    if (strcmp(argv[1], "--dem")      == 0) { return test_dem();      }
    if (strcmp(argv[1], "--sbst")     == 0) { return test_sbst();     }
    if (strcmp(argv[1], "--arbitrator") == 0) { return test_arbitrator(); }
    if (strcmp(argv[1], "--dynamics") == 0) { return test_dynamics(); }
    if (strcmp(argv[1], "--ota")      == 0) { return test_ota();      }
    if (strcmp(argv[1], "--idps")     == 0) { return test_idps();     }

    if ((argc > 2) && (strcmp(argv[1], "--trace") == 0)) { return write_traces(argv[2]); }

    printf("Unknown test: %s\n", argv[1]);
    return FAIL;
}
