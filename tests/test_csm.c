/**
 * =====================================================================================
 * @file        test_csm.c
 * @brief       Unit test of the crypto service manager with the model of the HSE in
 *              sim_hse.c. The main case is the answer that comes too late: it must not be
 *              taken for the answer to the next request.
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
#include "sim_hse.h"
#include "Csm_Hse.h"
#include "Dem.h"

#define KEY              CSM_KEYID_IPC_MAC_KEY
#define FULL             CSM_CMAC_AES128_TAG_BYTES
#define SHORT            CSM_CMAC_TRUNCATED_BYTES
#define FRAME_BYTES      (24U)
#define FILL             (0xEEU)
#define MAC_EVENT        DEM_EVENT_CSM_MAC_VERIFICATION_FAIL
#define KEY_EVENT        DEM_EVENT_CSM_KEY_NOT_VALID

#define RUN(test)        do { if ((test) != PASS) { return FAIL; } } while (0)

static uint8 TestData[CSM_MAX_DATA_BYTES + 1U];
static uint8 TestTag[SIM_HSE_TAG_BYTES + 4U];
static uint8 TestOut[CSM_MAX_DATA_BYTES + 1U];
static uint8 TestExpected[CSM_MAX_DATA_BYTES];
static uint8 TestIv[CSM_AES_BLOCK_BYTES];

/*=====================================================================================
 * Helpers
 *====================================================================================*/

/* Model and module in the state after a good start. No request is open. */
static Std_ReturnType start(void)
{
    SimHse_Start();
    return Csm_Init();
}

static boolean all_bytes(const uint8 *Bytes, uint32 Length, uint8 Value)
{
    boolean result = TRUE;
    uint32  i;

    for (i = 0U; i < Length; i++)
    {
        if (Bytes[i] != Value) { result = FALSE; }
    }
    return result;
}

/* The HSE answers the next requests with this code */
static void force_response(uint32 Response)
{
    SimHse.Force          = TRUE;
    SimHse.ForcedResponse = Response;
}

/* MAC of the first Length bytes of TestData in TestTag, calculated by the model */
static void sign(uint32 Length)
{
    SimHse_Tag(TestData, Length, TestTag);
}

static Crypto_ResultType generate(void)
{
    uint32 size = FULL;

    return Csm_MacGenerate(KEY, TestData, FRAME_BYTES, TestOut, &size);
}

static Crypto_ResultType verify(void)
{
    return Csm_MacVerify(KEY, TestData, FRAME_BYTES, TestTag, SHORT);
}

static Crypto_ResultType encrypt(void)
{
    return Csm_AES256_Encrypt(KEY, TestIv, TestData, 32U, TestOut);
}

static Crypto_ResultType draw(void)
{
    return Csm_GenerateRandom(TestOut, 32U);
}

/* All four services give the same result, and the HSE has received so many requests */
static boolean every_service_returns(Crypto_ResultType Result, uint32 Requests)
{
    const uint32 before = SimHse.Requests;

    return ((generate() == Result) && (verify() == Result) && (encrypt() == Result) &&
            (draw() == Result) && ((SimHse.Requests - before) == Requests)) ? TRUE : FALSE;
}

/*=====================================================================================
 * Initialization
 *====================================================================================*/
static int test_init(void)
{
    /* 1. Without initialization nothing is sent */
    SimHse_Start();
    CHECK(every_service_returns(CRYPTO_E_NOT_READY, 0U), "Service used before the initialization");

    /* 2. The port does not know the firmware: this is the state of Csm_Port.c */
    SimHse.PortFirmwareIds = E_NOT_OK;
    clear_event(MAC_EVENT);
    CHECK(Csm_Init() == E_NOT_OK, "Started without the identifiers of the firmware");
    CHECK(event_failed(MAC_EVENT) == TRUE, "Failed start not recorded");
    CHECK(every_service_returns(CRYPTO_E_NOT_READY, 0U), "Service used without identifiers");

    /* 3. A port that gives "generate" for "verify" would have every MAC accepted */
    SimHse_Start();
    SimHse.PortVerify = 1U;
    CHECK(Csm_Init() == E_NOT_OK, "Started with \"generate\" in place of \"verify\"");
    CHECK(every_service_returns(CRYPTO_E_NOT_READY, 0U), "Service used with a wrong identifier");

    /* 4. HSE firmware not initialized: the wait is bounded */
    SimHse_Start();
    SimHse.InitOk = FALSE;
    CHECK(Csm_Init() == E_NOT_OK, "Started without the HSE");
    CHECK(SimHse.Reads == CSM_HSE_MAX_POLLS, "Wait for the start of the HSE");
    CHECK(every_service_returns(CRYPTO_E_NOT_READY, 0U), "Service used without the HSE");

    /* 5. Success, and a later failure stops the services again */
    clear_event(MAC_EVENT);
    CHECK(start() == E_OK, "Csm_Init");
    CHECK(event_failed(MAC_EVENT) == FALSE, "Good start recorded as a fault");
    CHECK(SimHse.Reads == 1U, "Status of the HSE read more often than necessary");
    CHECK(every_service_returns(CRYPTO_E_OK, 4U) == FALSE, "Wrong MAC accepted");
    sign(FRAME_BYTES);
    CHECK(every_service_returns(CRYPTO_E_OK, 4U), "Service refused after the initialization");
    CHECK(SimHse.Errors == 0U, "Wrong access to the HSE");
    SimHse.PortFirmwareIds = E_NOT_OK;
    CHECK(Csm_Init() == E_NOT_OK, "Second start without identifiers");
    CHECK(every_service_returns(CRYPTO_E_NOT_READY, 0U), "Service used after a failed second start");
    return PASS;
}

/*=====================================================================================
 * Generation of a MAC
 *====================================================================================*/
static int test_generate(void)
{
    static const uint32 lengths[5] = { 1U, 15U, 16U, CSM_MAX_DATA_BYTES - 1U, CSM_MAX_DATA_BYTES };
    static const uint32 buffers[3] = { FULL, SHORT, FULL + 4U };
    uint32 size;
    uint32 i;

    CHECK(start() == E_OK, "Csm_Init");

    /* 1. The complete MAC for all lengths of the data */
    for (i = 0U; i < 5U; i++)
    {
        size = FULL;
        sign(lengths[i]);
        CHECK(Csm_MacGenerate(KEY, TestData, lengths[i], TestOut, &size) == CRYPTO_E_OK, "MacGenerate");
        CHECK((size == FULL) && (memcmp(TestOut, TestTag, FULL) == 0), "MAC is not the one of the HSE");
    }

    /* 2. A shorter buffer receives the leading bytes, a longer one 16 bytes. Nothing is
     *    written behind them */
    sign(FRAME_BYTES);
    for (i = 0U; i < 3U; i++)
    {
        const uint32 used = (buffers[i] < FULL) ? buffers[i] : FULL;

        (void)memset(TestOut, FILL, sizeof(TestOut));
        size = buffers[i];
        CHECK(Csm_MacGenerate(KEY, TestData, FRAME_BYTES, TestOut, &size) == CRYPTO_E_OK, "MacGenerate");
        CHECK((size == used) && (memcmp(TestOut, TestTag, used) == 0), "MAC in a buffer of another size");
        CHECK(all_bytes(&TestOut[used], (uint32)sizeof(TestOut) - used, FILL), "Written behind the MAC");
    }
    CHECK(SimHse.Errors == 0U, "Wrong access to the HSE");

    /* 3. Refused without a request, and nothing is written */
    (void)memset(TestOut, FILL, sizeof(TestOut));
    i    = SimHse.Requests;
    size = SHORT - 1U;
    CHECK(Csm_MacGenerate(KEY, TestData, FRAME_BYTES, TestOut, &size) == CRYPTO_E_SMALL_BUFFER, "7 bytes accepted");
    CHECK(size == (SHORT - 1U), "Length changed without a MAC");
    size = FULL;
    CHECK(Csm_MacGenerate(KEY, NULL_PTR, FRAME_BYTES, TestOut, &size) == CRYPTO_E_PARAM, "NULL data accepted");
    CHECK(Csm_MacGenerate(KEY, TestData, FRAME_BYTES, NULL_PTR, &size) == CRYPTO_E_PARAM, "NULL buffer accepted");
    CHECK(Csm_MacGenerate(KEY, TestData, FRAME_BYTES, TestOut, NULL_PTR) == CRYPTO_E_PARAM, "NULL length accepted");
    CHECK(Csm_MacGenerate(KEY, TestData, 0U, TestOut, &size) == CRYPTO_E_PARAM, "Empty data accepted");
    CHECK(Csm_MacGenerate(KEY, TestData, CSM_MAX_DATA_BYTES + 1U, TestOut, &size) == CRYPTO_E_PARAM, "Too much data accepted");
    CHECK((SimHse.Requests == i) && (size == FULL), "Request despite a wrong parameter");
    CHECK(all_bytes(TestOut, (uint32)sizeof(TestOut), FILL), "Written despite a wrong parameter");
    return PASS;
}

/*=====================================================================================
 * Verification of a MAC
 *====================================================================================*/
static int test_verify(void)
{
    uint32 length;
    uint32 bit;
    uint32 requests;

    CHECK(start() == E_OK, "Csm_Init");
    sign(FRAME_BYTES);

    /* 1. Every permitted length of the MAC. Each changed bit of the MAC is noticed */
    for (length = SHORT; length <= FULL; length++)
    {
        CHECK(Csm_MacVerify(KEY, TestData, FRAME_BYTES, TestTag, length) == CRYPTO_E_OK, "Genuine MAC refused");
        CHECK(event_failed(MAC_EVENT) == FALSE, "Genuine MAC recorded as a fault");
        for (bit = 0U; bit < (8U * length); bit++)
        {
            TestTag[bit / 8U] ^= (uint8)(1U << (bit % 8U));
            CHECK(Csm_MacVerify(KEY, TestData, FRAME_BYTES, TestTag, length) == CRYPTO_E_AUTH_FAILED, "Forged MAC accepted");
            TestTag[bit / 8U] ^= (uint8)(1U << (bit % 8U));
        }
        CHECK(event_failed(MAC_EVENT) == TRUE, "Forged MAC not recorded");
    }

    /* 2. Each changed bit of the data, and data of another length */
    for (bit = 0U; bit < (8U * FRAME_BYTES); bit++)
    {
        TestData[bit / 8U] ^= (uint8)(1U << (bit % 8U));
        CHECK(verify() == CRYPTO_E_AUTH_FAILED, "Changed data accepted");
        TestData[bit / 8U] ^= (uint8)(1U << (bit % 8U));
    }
    CHECK(Csm_MacVerify(KEY, TestData, FRAME_BYTES - 1U, TestTag, FULL) == CRYPTO_E_AUTH_FAILED, "Shorter data accepted");
    CHECK(Csm_MacVerify(KEY, TestData, FRAME_BYTES + 1U, TestTag, FULL) == CRYPTO_E_AUTH_FAILED, "Longer data accepted");
    CHECK(verify() == CRYPTO_E_OK, "Genuine MAC refused");
    sign(CSM_MAX_DATA_BYTES);
    CHECK(Csm_MacVerify(KEY, TestData, CSM_MAX_DATA_BYTES, TestTag, FULL) == CRYPTO_E_OK, "Longest data refused");
    CHECK(SimHse.Errors == 0U, "Wrong access to the HSE");

    /* 3. Refused without a request */
    requests = SimHse.Requests;
    CHECK(Csm_MacVerify(KEY, NULL_PTR, FRAME_BYTES, TestTag, FULL) == CRYPTO_E_PARAM, "NULL data accepted");
    CHECK(Csm_MacVerify(KEY, TestData, FRAME_BYTES, NULL_PTR, FULL) == CRYPTO_E_PARAM, "NULL MAC accepted");
    CHECK(Csm_MacVerify(KEY, TestData, 0U, TestTag, FULL) == CRYPTO_E_PARAM, "Empty data accepted");
    CHECK(Csm_MacVerify(KEY, TestData, CSM_MAX_DATA_BYTES + 1U, TestTag, FULL) == CRYPTO_E_PARAM, "Too much data accepted");
    CHECK(Csm_MacVerify(KEY, TestData, FRAME_BYTES, TestTag, SHORT - 1U) == CRYPTO_E_PARAM, "MAC of 7 bytes accepted");
    CHECK(Csm_MacVerify(KEY, TestData, FRAME_BYTES, TestTag, FULL + 1U) == CRYPTO_E_PARAM, "MAC of 17 bytes accepted");
    CHECK(SimHse.Requests == requests, "Request despite a wrong parameter");
    return PASS;
}

/*=====================================================================================
 * Response codes and keys
 *====================================================================================*/
static int test_responses(void)
{
    static const struct { uint32 Response; Crypto_ResultType Result; } codes[10] = {
        { 0x55A5A164U, CRYPTO_E_AUTH_FAILED },    { 0xA5AA51B2U, CRYPTO_E_KEY_NOT_VALID },
        { 0xA5AA52B4U, CRYPTO_E_KEY_NOT_VALID },  { 0xA5AA5317U, CRYPTO_E_KEY_NOT_VALID },
        { 0x55A5A26AU, CRYPTO_E_REFUSED },        { 0xAA55A21CU, CRYPTO_E_REFUSED },
        { 0x33D6D4F1U, CRYPTO_E_REFUSED },        { 0x00000000U, CRYPTO_E_REFUSED },
        { 0x00000001U, CRYPTO_E_REFUSED },        { 0xFFFFFFFFU, CRYPTO_E_REFUSED } };
    uint32 size;
    uint32 i;

    CHECK(start() == E_OK, "Csm_Init");
    sign(FRAME_BYTES);

    /* 1. The codes of the HSE, for all services */
    for (i = 0U; i < 10U; i++)
    {
        force_response(codes[i].Response);
        CHECK(every_service_returns(codes[i].Result, 4U), "Response of the HSE");
    }

    /* 2. Success has one code only. With one bit changed it is not success */
    for (i = 0U; i < 32U; i++)
    {
        force_response(0x55A5AA33U ^ ((uint32)1U << i));
        CHECK(every_service_returns(CRYPTO_E_REFUSED, 4U), "Response with a wrong bit accepted");
    }

    /* 3. After a failure there is no MAC in the buffer */
    (void)memset(TestOut, FILL, sizeof(TestOut));
    size = FULL;
    CHECK(Csm_MacGenerate(KEY, TestData, FRAME_BYTES, TestOut, &size) == CRYPTO_E_REFUSED, "Response");
    CHECK((size == 0U) && all_bytes(TestOut, FULL, 0U), "MAC given out after a failure");

    /* 4. A MAC of another length than requested is not used */
    SimHse.Force = FALSE;
    for (i = 0U; i <= (FULL + 1U); i++)
    {
        SimHse.ReturnedTagLength = i;
        size = FULL;
        CHECK((Csm_MacGenerate(KEY, TestData, FRAME_BYTES, TestOut, &size) == CRYPTO_E_OK) == (i == FULL), "Length of the MAC");
        CHECK(size == ((i == FULL) ? FULL : 0U), "Length after the generation");
        CHECK(all_bytes(TestOut, FULL, 0U) == ((i == FULL) ? FALSE : TRUE), "MAC of a wrong length given out");
    }
    CHECK(SimHse.Errors == 0U, "Wrong access to the HSE");
    return PASS;
}

static int test_keys(void)
{
    CHECK(start() == E_OK, "Csm_Init");
    sign(FRAME_BYTES);
    clear_event(MAC_EVENT);
    clear_event(KEY_EVENT);

    /* 1. No request without a key. Handles of catalog 0 are keys of NXP, not of the vehicle */
    SimHse.PortKey = E_NOT_OK;
    CHECK((generate() == CRYPTO_E_KEY_NOT_VALID) && (verify() == CRYPTO_E_KEY_NOT_VALID) &&
          (encrypt() == CRYPTO_E_KEY_NOT_VALID), "Key refused by the port was used");
    CHECK((event_failed(KEY_EVENT) == TRUE) && (event_failed(MAC_EVENT) == FALSE), "Event of a missing key");
    SimHse.PortKey       = E_OK;
    SimHse.PortKeyHandle = 0xFFFFFFFFU;
    CHECK(verify() == CRYPTO_E_KEY_NOT_VALID, "Invalid handle was used");
    SimHse.PortKeyHandle = 0x00000000U;
    CHECK(verify() == CRYPTO_E_KEY_NOT_VALID, "Handle 0 was used");
    SimHse.PortKeyHandle = 0x0000FFFFU;
    CHECK(verify() == CRYPTO_E_KEY_NOT_VALID, "Key of catalog 0 was used");
    CHECK(SimHse.Requests == 0U, "Request without a key");

    /* 2. A slot without a key is refused by the HSE */
    SimHse.PortKeyHandle = SIM_HSE_KEY_HANDLE + 1U;
    CHECK((generate() == CRYPTO_E_KEY_NOT_VALID) && (verify() == CRYPTO_E_KEY_NOT_VALID) &&
          (encrypt() == CRYPTO_E_KEY_NOT_VALID), "Empty key slot was used");
    CHECK(SimHse.Requests == 3U, "Request with an empty key slot");
    SimHse.PortKeyHandle = SIM_HSE_KEY_HANDLE;
    CHECK(verify() == CRYPTO_E_OK, "Genuine MAC refused");
    CHECK(SimHse.Errors == 0U, "Wrong access to the HSE");
    return PASS;
}

/*=====================================================================================
 * Time-out and late answer
 *====================================================================================*/
static int test_late_answer(void)
{
    Csm_HseSharedMemoryType before;
    Csm_HseSharedMemoryType after;
    uint32 reads;

    CHECK(start() == E_OK, "Csm_Init");
    sign(FRAME_BYTES);

    /* 1. A genuine MAC, and the HSE does not answer in time */
    SimHse.Silent = TRUE;
    reads = SimHse.Reads;
    CHECK(verify() == CRYPTO_E_TIMEOUT, "Result without an answer of the HSE");
    CHECK((SimHse.Reads - reads) == (CSM_HSE_MAX_POLLS + 4U), "Wait for the answer is not bounded as documented");
    CHECK(event_failed(MAC_EVENT) == TRUE, "Time-out not recorded");

    /* 2. Until the answer has come, the HSE may still read the shared memory: it stays as it
     *    is, and there is no second request. A new start does not change this */
    before = Csm_HseShared;
    CHECK(every_service_returns(CRYPTO_E_BUSY, 0U), "Second request while the first is open");
    CHECK(Csm_Init() == E_OK, "Csm_Init with an open request");
    CHECK(every_service_returns(CRYPTO_E_BUSY, 0U), "Open request forgotten by Csm_Init");
    after = Csm_HseShared;
    CHECK(memcmp(&before, &after, sizeof(before)) == 0, "Shared memory changed while a request is open");

    /* 3. The answer "MAC is genuine" comes late. The next MAC is forged: it is checked by
     *    itself, and the late answer is not used for it */
    SimHse_AnswerNow();
    SimHse.Silent = FALSE;
    TestTag[0] ^= 0x01U;
    CHECK(verify() == CRYPTO_E_AUTH_FAILED, "Late answer used for a forged MAC");
    CHECK(SimHse.Requests == 2U, "Forged MAC not checked by the HSE");
    TestTag[0] ^= 0x01U;
    CHECK(verify() == CRYPTO_E_OK, "Genuine MAC refused after a late answer");

    /* 4. The same with a second time-out: the late answer does not end the next wait either */
    SimHse.Silent = TRUE;
    CHECK(verify() == CRYPTO_E_TIMEOUT, "Result without an answer of the HSE");
    SimHse_AnswerNow();
    TestTag[0] ^= 0x01U;
    CHECK(verify() == CRYPTO_E_TIMEOUT, "Late answer used while the HSE is silent");
    TestTag[0] ^= 0x01U;
    SimHse_AnswerNow();
    SimHse.Silent = FALSE;
    CHECK(every_service_returns(CRYPTO_E_OK, 4U), "Service refused after the last late answer");
    CHECK(SimHse.Errors == 0U, "Wrong access to the HSE");

    /* 5. The wait ends with the answer: four reads for the channel, three without an answer,
     *    the one that shows it, and the answer itself */
    SimHse.Delay = 3U;
    reads = SimHse.Reads;
    CHECK(verify() == CRYPTO_E_OK, "Genuine MAC refused");
    CHECK((SimHse.Reads - reads) == 9U, "The wait goes on after the answer");

    /* 6. The answer in the last read still counts, one read later it is a time-out */
    SimHse.Delay = CSM_HSE_MAX_POLLS - 1U;
    CHECK(verify() == CRYPTO_E_OK, "Answer at the end of the wait not used");
    SimHse.Delay = CSM_HSE_MAX_POLLS;
    CHECK(verify() == CRYPTO_E_TIMEOUT, "Longer wait than documented");
    SimHse_AnswerNow();
    CHECK(verify() == CRYPTO_E_OK, "Genuine MAC refused after a late answer");
    CHECK(SimHse.Errors == 0U, "Wrong access to the HSE");
    return PASS;
}

static int test_channel(void)
{
    /* The channel is busy, its transmit register is not empty, or an answer that belongs to
     * no request stays: no request in any of the three states */
    CHECK(start() == E_OK, "Csm_Init");
    sign(FRAME_BYTES);
    SimHse.Busy = TRUE;
    CHECK(every_service_returns(CRYPTO_E_BUSY, 0U), "Request on a busy channel");
    SimHse.Busy = FALSE;
    SimHse.Full = TRUE;
    CHECK(every_service_returns(CRYPTO_E_BUSY, 0U), "Request with a full transmit register");
    SimHse.Full  = FALSE;
    SimHse.Stuck = TRUE;
    CHECK(every_service_returns(CRYPTO_E_BUSY, 0U), "Request while an answer is pending");
    SimHse.Stuck = FALSE;
    CHECK(every_service_returns(CRYPTO_E_OK, 4U), "Service refused on a free channel");

    /* A request without an answer, and the channel looks free. The HSE may still use the shared
     * memory, so the request stays open until its answer comes */
    SimHse.Silent = TRUE;
    CHECK(verify() == CRYPTO_E_TIMEOUT, "Result without an answer of the HSE");
    SimHse.Lost = TRUE;
    CHECK(every_service_returns(CRYPTO_E_BUSY, 0U), "Request while the last one has no answer");
    SimHse_AnswerNow();
    SimHse.Silent = FALSE;
    SimHse.Lost   = FALSE;
    CHECK(every_service_returns(CRYPTO_E_OK, 4U), "Service refused after the answer");
    CHECK(SimHse.Errors == 0U, "Wrong access to the HSE");
    return PASS;
}

/*=====================================================================================
 * Encryption
 *====================================================================================*/
static int test_encrypt(void)
{
    static const uint32 lengths[3] = { 16U, 48U, CSM_MAX_DATA_BYTES };
    Csm_HseSharedMemoryType shared;
    uint32 requests;
    uint32 i;

    CHECK(start() == E_OK, "Csm_Init");

    /* 1. Ciphertext of the HSE, nothing behind it, and no plaintext left in the shared memory */
    for (i = 0U; i < 3U; i++)
    {
        (void)memset(TestOut, FILL, sizeof(TestOut));
        SimHse_Cipher(TestIv, TestData, lengths[i], TestExpected);
        CHECK(Csm_AES256_Encrypt(KEY, TestIv, TestData, lengths[i], TestOut) == CRYPTO_E_OK, "Encrypt");
        CHECK(memcmp(TestOut, TestExpected, lengths[i]) == 0, "Ciphertext is not the one of the HSE");
        CHECK(all_bytes(&TestOut[lengths[i]], (uint32)sizeof(TestOut) - lengths[i], FILL), "Written behind the ciphertext");
        shared = Csm_HseShared;
        CHECK(all_bytes(shared.Input, lengths[i], 0U), "Plaintext left in the shared memory");
    }

    /* 2. Input and output in one buffer */
    SimHse_Cipher(TestIv, TestData, 48U, TestExpected);
    (void)memcpy(TestOut, TestData, 48U);
    CHECK(Csm_AES256_Encrypt(KEY, TestIv, TestOut, 48U, TestOut) == CRYPTO_E_OK, "Encrypt in place");
    CHECK(memcmp(TestOut, TestExpected, 48U) == 0, "Ciphertext in place");

    /* 3. After a failure the output is unchanged, and the plaintext is gone */
    (void)memset(TestOut, FILL, sizeof(TestOut));
    force_response(0x33D6D4F1U);
    CHECK(encrypt() == CRYPTO_E_REFUSED, "Response");
    SimHse.Force  = FALSE;
    SimHse.Silent = TRUE;
    CHECK(encrypt() == CRYPTO_E_TIMEOUT, "Result without an answer of the HSE");
    shared = Csm_HseShared;
    CHECK(all_bytes(shared.Input, 32U, 0U), "Plaintext left after a time-out");
    CHECK(all_bytes(TestOut, (uint32)sizeof(TestOut), FILL), "Output written after a failure");
    SimHse_AnswerNow();
    SimHse.Silent = FALSE;
    CHECK(encrypt() == CRYPTO_E_OK, "Encrypt after a late answer");
    CHECK(SimHse.Errors == 0U, "Wrong access to the HSE");

    /* 4. Refused without a request */
    requests = SimHse.Requests;
    CHECK(Csm_AES256_Encrypt(KEY, NULL_PTR, TestData, 16U, TestOut) == CRYPTO_E_PARAM, "NULL vector accepted");
    CHECK(Csm_AES256_Encrypt(KEY, TestIv, NULL_PTR, 16U, TestOut) == CRYPTO_E_PARAM, "NULL input accepted");
    CHECK(Csm_AES256_Encrypt(KEY, TestIv, TestData, 16U, NULL_PTR) == CRYPTO_E_PARAM, "NULL output accepted");
    CHECK(Csm_AES256_Encrypt(KEY, TestIv, TestData, 0U, TestOut) == CRYPTO_E_PARAM, "Empty input accepted");
    CHECK(Csm_AES256_Encrypt(KEY, TestIv, TestData, CSM_MAX_DATA_BYTES + 16U, TestOut) == CRYPTO_E_PARAM, "Too much data accepted");
    CHECK(Csm_AES256_Encrypt(KEY, TestIv, TestData, 17U, TestOut) == CRYPTO_E_PARAM, "Incomplete block accepted");
    CHECK(SimHse.Requests == requests, "Request despite a wrong parameter");
    return PASS;
}

/*=====================================================================================
 * Random numbers
 *====================================================================================*/
static int test_random(void)
{
    static const uint32 lengths[5] = { 1U, 31U, 32U, 33U, CSM_MAX_RANDOM_BYTES };
    Csm_HseSharedMemoryType shared;
    uint32 requests;
    uint32 i;
    uint32 k;

    CHECK(start() == E_OK, "Csm_Init");
    for (k = 0U; k < CSM_MAX_RANDOM_BYTES; k++) { TestExpected[k] = SimHse_Random(k); }

    /* 1. The HSE gives at least 32 bytes. The caller receives as many as requested, and no
     *    copy stays in the shared memory */
    for (i = 0U; i < 5U; i++)
    {
        (void)memset(TestOut, FILL, sizeof(TestOut));
        CHECK(Csm_GenerateRandom(TestOut, lengths[i]) == CRYPTO_E_OK, "GenerateRandom");
        CHECK(SimHse.RandomLength == ((lengths[i] < 32U) ? 32U : lengths[i]), "Length of the request");
        CHECK(memcmp(TestOut, TestExpected, lengths[i]) == 0, "Random numbers are not the ones of the HSE");
        CHECK(all_bytes(&TestOut[lengths[i]], (uint32)sizeof(TestOut) - lengths[i], FILL), "Written behind the random numbers");
        shared = Csm_HseShared;
        CHECK(all_bytes(shared.Output, SimHse.RandomLength, 0U), "Random numbers left in the shared memory");
    }

    /* 2. The generator is not ready, or the request fails: the buffer stays as it is */
    (void)memset(TestOut, FILL, sizeof(TestOut));
    SimHse.RngOk = FALSE;
    requests     = SimHse.Requests;
    CHECK(draw() == CRYPTO_E_ENTROPY_EXHAUSTED, "Random numbers without a generator");
    CHECK(SimHse.Requests == requests, "Request without a generator");
    SimHse.RngOk = TRUE;
    force_response(0x33D6D4F1U);
    CHECK(draw() == CRYPTO_E_REFUSED, "Response");
    SimHse.Force = FALSE;
    CHECK(all_bytes(TestOut, (uint32)sizeof(TestOut), FILL), "Buffer written after a failure");
    CHECK(SimHse.Errors == 0U, "Wrong access to the HSE");

    /* 3. Refused without a request */
    requests = SimHse.Requests;
    CHECK(Csm_GenerateRandom(NULL_PTR, 32U) == CRYPTO_E_PARAM, "NULL buffer accepted");
    CHECK(Csm_GenerateRandom(TestOut, 0U) == CRYPTO_E_PARAM, "Length 0 accepted");
    CHECK(Csm_GenerateRandom(TestOut, CSM_MAX_RANDOM_BYTES + 1U) == CRYPTO_E_PARAM, "513 bytes accepted");
    CHECK(SimHse.Requests == requests, "Request despite a wrong parameter");
    return PASS;
}

/*=====================================================================================
 * Diagnostic event
 *====================================================================================*/
static int test_event(void)
{
    CHECK(start() == E_OK, "Csm_Init");
    sign(FRAME_BYTES);

    /* A generated MAC, a ciphertext or a random number says nothing about received MACs:
     * only a genuine one takes testFailed back */
    TestTag[0] ^= 0x01U;
    CHECK(verify() == CRYPTO_E_AUTH_FAILED, "Forged MAC accepted");
    TestTag[0] ^= 0x01U;
    CHECK((generate() == CRYPTO_E_OK) && (encrypt() == CRYPTO_E_OK) && (draw() == CRYPTO_E_OK), "Services");
    CHECK(event_failed(MAC_EVENT) == TRUE, "Forged MAC taken back without a genuine one");
    SimHse.PortKey = E_NOT_OK;
    CHECK(verify() == CRYPTO_E_KEY_NOT_VALID, "Key refused by the port was used");
    CHECK(event_failed(MAC_EVENT) == TRUE, "Forged MAC taken back by a request without a key");
    SimHse.PortKey = E_OK;
    CHECK(verify() == CRYPTO_E_OK, "Genuine MAC refused");
    CHECK(event_failed(MAC_EVENT) == FALSE, "Genuine MAC does not take the event back");

    /* A failed generation is recorded as well */
    force_response(0x33D6D4F1U);
    CHECK(generate() == CRYPTO_E_REFUSED, "Response");
    CHECK(event_failed(MAC_EVENT) == TRUE, "Failed generation not recorded");
    return PASS;
}

int test_csm(void)
{
    uint32 i;

    for (i = 0U; i < sizeof(TestData); i++) { TestData[i] = (uint8)((i * 37U) + 11U); }
    for (i = 0U; i < sizeof(TestIv); i++)   { TestIv[i]   = (uint8)(0xC0U + i); }

    RUN(test_init());
    RUN(test_generate());
    RUN(test_verify());
    RUN(test_responses());
    RUN(test_keys());
    RUN(test_late_answer());
    RUN(test_channel());
    RUN(test_encrypt());
    RUN(test_random());
    RUN(test_event());

    printf("PASS: Csm (MAC, late answer, response codes, keys, AES-CBC, random numbers)\n");
    return PASS;
}
