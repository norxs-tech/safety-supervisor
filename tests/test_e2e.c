/**
 * =====================================================================================
 * @file        test_e2e.c
 * @brief       CRC-16, E2E Profile 5 and Profile 22: example vectors of AUTOSAR, every flipped
 *              bit, counter, bounds and missing arguments.
 * @project     Autonomous Safety-Supervisor Gateway (SEooC)
 * @standards   ISO 26262-6 (unit verification)
 * @author      norxs-lab
 * @copyright   (c) 2026 norxs Technology LLC. All rights reserved.
 *              Contact: contact@norxs.com | https://www.norxs.com/
 * @license     SPDX-License-Identifier: LicenseRef-norxs-RI-1.0
 * =====================================================================================
 */

#include <string.h>
#include "test_support.h"
#include "E2E.h"

/*=====================================================================================
 * crc-kat: CRC-16-CCITT known-answer test
 *  Reference vector: CRC-16/CCITT-FALSE("123456789") = 0x29B1
 *  (init 0xFFFF, poly 0x1021, no reflection, no final XOR)
 *====================================================================================*/
int test_crc_kat(void)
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
int test_e2e_p5(void)
{
    static uint8 longest[E2E_P5_MAX_DATA_BYTES + 1U];
    /* Example vectors of AUTOSAR PRS_E2EProtocol, Profile 5: Data ID 0x1234, counter 0,
     * user data zero */
    static const uint8 vecShort[8]   = { 0x1CU, 0xCAU, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U };
    static const uint8 vecOffset[16] = { 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U,
                                         0x28U, 0x91U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U };
    E2E_P5ConfigType cfg = { .Offset = 0U, .DataLength = 64U, .DataID = 0x1234U,
                             .MaxDeltaCounter = 1U };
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
    CHECK(status == E2E_P_STATUS_OK, "P5 receiver did not re-synchronize");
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

    /* 8. Each limit alone: a length in bits that ends inside a byte, and a frame that is one
     *    byte too long while its layout fits */
    other = cfg;
    other.Offset = 0U;
    other.DataLength = 129U;
    CHECK(E2E_P5Protect(&other, &tx, buf, 16U) == E_NOT_OK, "P5Protect: length not on a byte");
    CHECK(E2E_P5Check(&other, &rx, buf, 16U, &status) == E_NOT_OK, "P5Check: length not on a byte");
    CHECK(status == E2E_P_STATUS_ERROR, "P5Check: status for a length not on a byte");
    other.DataLength = (uint16)((E2E_P5_MAX_DATA_BYTES + 1U) * 8U);
    CHECK(E2E_P5Protect(&other, &tx, longest, E2E_P5_MAX_DATA_BYTES + 1U) == E_NOT_OK,
          "P5Protect: frame above the longest data");
    CHECK(E2E_P5Check(&other, &rx, longest, E2E_P5_MAX_DATA_BYTES + 1U, &status) == E_NOT_OK,
          "P5Check: frame above the longest data");
    other.DataLength = (uint16)(E2E_P5_MAX_DATA_BYTES * 8U);
    CHECK(E2E_P5ProtectInit(&tx) == E_OK, "P5ProtectInit");
    CHECK(E2E_P5CheckInit(&rx) == E_OK, "P5CheckInit");
    CHECK(E2E_P5Protect(&other, &tx, longest, E2E_P5_MAX_DATA_BYTES) == E_OK, "P5Protect: longest frame");
    CHECK(E2E_P5Check(&other, &rx, longest, E2E_P5_MAX_DATA_BYTES, &status) == E_OK, "P5Check: longest frame");
    CHECK(status == E2E_P_STATUS_OK, "P5 longest frame not OK");

    printf("PASS: E2E Profile 5 (AUTOSAR vectors, bit errors, counter, bounds)\n");
    return PASS;
}

/*=====================================================================================
 * e2e-p22: Profile 22
 *====================================================================================*/
int test_e2e_p22(void)
{
    /* Example vectors of AUTOSAR PRS_E2EProtocol, Profile 22: Data ID list 0x01..0x10,
     * 8 bytes, user data zero, counter 1..8 */
    static const uint8 vecCrc[8] = { 0x1BU, 0x98U, 0x31U, 0x0DU, 0x18U, 0x9BU, 0x65U, 0x08U };
    static const uint8 kat[9]    = { '1','2','3','4','5','6','7','8','9' };
    E2E_P22ConfigType cfg = { .DataIDList = { 0U }, .Offset = 0U, .DataLength = 64U,
                              .MaxDeltaCounter = 1U };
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
 * e2e-null: defensive null-pointer rejection (CERT EXP34-C)
 *====================================================================================*/
int test_e2e_null(void)
{
    uint8 buf[8] = { 0 };
    E2E_P5ConfigType  cfg5;
    E2E_P22ConfigType cfg22;
    E2E_P5CheckStateType  rx5;
    E2E_P22CheckStateType rx22;
    E2E_PCheckStatusType  status = E2E_P_STATUS_ERROR;
    E2E_P5ProtectStateType  tx5;
    E2E_P22ProtectStateType tx22;

    (void)memset(&cfg5,  0, sizeof(cfg5));
    (void)memset(&cfg22, 0, sizeof(cfg22));
    (void)memset(&rx5,   0, sizeof(rx5));
    (void)memset(&rx22,  0, sizeof(rx22));
    (void)memset(&tx5,   0, sizeof(tx5));
    (void)memset(&tx22,  0, sizeof(tx22));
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

    /* Each remaining pointer alone, so that every one of them is shown to be checked */
    status = E2E_P_STATUS_OK;
    CHECK(E2E_P5Check(&cfg5, NULL_PTR, buf, 8U, &status) == E_NOT_OK, "P5Check accepted NULL State");
    CHECK(status == E2E_P_STATUS_ERROR, "P5Check Status not ERROR on NULL State");
    status = E2E_P_STATUS_OK;
    CHECK(E2E_P5Check(&cfg5, &rx5, NULL_PTR, 8U, &status) == E_NOT_OK, "P5Check accepted NULL Data");
    CHECK(status == E2E_P_STATUS_ERROR, "P5Check Status not ERROR on NULL Data");
    status = E2E_P_STATUS_OK;
    CHECK(E2E_P22Check(NULL_PTR, &rx22, buf, 8U, &status) == E_NOT_OK, "P22Check accepted NULL Config");
    CHECK(status == E2E_P_STATUS_ERROR, "P22Check Status not ERROR on NULL Config");
    status = E2E_P_STATUS_OK;
    CHECK(E2E_P22Check(&cfg22, NULL_PTR, buf, 8U, &status) == E_NOT_OK, "P22Check accepted NULL State");
    CHECK(status == E2E_P_STATUS_ERROR, "P22Check Status not ERROR on NULL State");
    CHECK(E2E_P5Protect(NULL_PTR, &tx5, buf, 8U) == E_NOT_OK, "P5Protect accepted NULL Config");
    CHECK(E2E_P5Protect(&cfg5, NULL_PTR, buf, 8U) == E_NOT_OK, "P5Protect accepted NULL State");
    CHECK(E2E_P5Protect(&cfg5, &tx5, NULL_PTR, 8U) == E_NOT_OK, "P5Protect accepted NULL Data");
    CHECK(E2E_P22Protect(&cfg22, NULL_PTR, buf, 8U) == E_NOT_OK, "P22Protect accepted NULL State");
    CHECK(E2E_P22Protect(&cfg22, &tx22, NULL_PTR, 8U) == E_NOT_OK, "P22Protect accepted NULL Data");
    CHECK(E2E_P5Protect(&cfg5, &tx5, buf, 8U) == E_OK, "P5Protect refused valid arguments");
    CHECK(E2E_P22Protect(&cfg22, &tx22, buf, 8U) == E_OK, "P22Protect refused valid arguments");

    printf("PASS: E2E defensive null-pointer rejection\n");
    return PASS;
}
