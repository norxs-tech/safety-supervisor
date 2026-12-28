/**
 * =====================================================================================
 * @file        test_idps.c
 * @brief       SOME/IP firewall: byte order, allow-list, message authentication, length, and the
 *              limit of packets for each pair of source and service.
 * @project     Autonomous Safety-Supervisor Gateway (SEooC)
 * @standards   ISO 26262-6 (unit verification), UN R155
 * @author      norxs-lab
 * @copyright   (c) 2026 norxs Technology LLC. All rights reserved.
 *              Contact: contact@norxs.com | https://www.norxs.com/
 * @license     SPDX-License-Identifier: LicenseRef-norxs-RI-1.0
 * =====================================================================================
 */

#include <stdlib.h>
#include <string.h>
#include "test_support.h"
#include "Csm.h"
#include "IPC_RingBuffer.h"
#include "app_idps.h"
#include "sim_hse.h"
#include "sim_network.h"

#define COMMANDS        SIM_NETWORK_COMMANDS

/* Command with a payload of this size, MAC included */
static uint32 make_command(uint8 *pkt, uint32 payload)
{
    static const uint8 data[32] = { 0x5AU };

    return SimNetwork_MakeCommand(pkt, data, payload - SIM_NETWORK_MAC_BYTES);
}

/* One command in each cycle of the safety chain. This rate is inside the limit */
static bool send_in_step(const uint8 *pkt, uint32 len)
{
    SimNetwork.Time_ns += 10000000ULL;
    return IDPS_ProcessPacket(0x0A000002U, pkt, len);
}

/* An AI command passes only if the HSE has confirmed the MAC of this packet */
static int test_idps_mac(void)
{
    uint8  pkt[64];
    uint32 len;
    uint32 i;

    IDPS_Init();
    SimHse_Start();

    /* 1. The crypto service manager is not ready: no command passes, other services do */
    len = make_command(pkt, 24U);
    CHECK(!send_in_step(pkt, len), "Command forwarded without the HSE");
    CHECK(Csm_Init() == E_OK, "Csm_Init");
    CHECK(send_in_step(pkt, len), "Valid MAC dropped");

    /* 2. Every changed bit of the payload and of the MAC */
    for (i = 0U; i < (8U * 24U); i++)
    {
        pkt[16U + (i / 8U)] ^= (uint8)(1U << (i % 8U));
        CHECK(!send_in_step(pkt, len), "Wrong MAC forwarded");
        pkt[16U + (i / 8U)] ^= (uint8)(1U << (i % 8U));
    }
    CHECK(send_in_step(pkt, len), "Valid MAC dropped");

    /* 3. The HSE is silent: a valid command is dropped. Its late answer does not help the
     *    forged command that comes next */
    SimHse.Silent = TRUE;
    CHECK(!send_in_step(pkt, len), "Forwarded without an answer of the HSE");
    SimHse_AnswerNow();
    SimHse.Silent = FALSE;
    pkt[16] ^= 0x01U;
    CHECK(!send_in_step(pkt, len), "Forged command forwarded with the answer of the last one");
    pkt[16] ^= 0x01U;
    CHECK(send_in_step(pkt, len), "Valid MAC dropped");

    /* 4. At least one byte in front of the MAC */
    len = make_command(pkt, 9U);
    CHECK(send_in_step(pkt, len), "Shortest command dropped");
    i   = SimHse.Requests;
    len = SimNetwork_MakeMessage(pkt, COMMANDS, 8U);
    CHECK(!send_in_step(pkt, len), "Command too short for a MAC forwarded");
    len = SimNetwork_MakeMessage(pkt, COMMANDS, 0U);
    CHECK(!send_in_step(pkt, len), "Empty command forwarded");
    CHECK((SimHse.Requests == i) && (SimHse.Errors == 0U), "Request without a MAC");

    /* 5. A command above the rate limit does not reach the HSE: a flood of packets cannot
     *    occupy it */
    IDPS_Init();
    len = make_command(pkt, 24U);
    i   = SimHse.Requests;
    while (IDPS_ProcessPacket(0x0A000002U, pkt, len)) { }
    CHECK((SimHse.Requests - i) == 20U, "Burst of commands");
    CHECK(!IDPS_ProcessPacket(0x0A000002U, pkt, len), "Command above the limit forwarded");
    CHECK((SimHse.Requests - i) == 20U, "Request for a command above the limit");
    return PASS;
}

/*=====================================================================================
 * Limits of the services
 *====================================================================================*/
#define SERVICES    (5U)

static const struct { uint16 Service; uint32 Period_us; } limits[SERVICES] = {
    { 0x1234U, 100000U }, { COMMANDS, 5000U }, { 0x1236U, 100000U }, { 0x1237U, 100000U }, { 0x1238U, 100000U } };

/* Packets of a new source, one in every Period_us. Returns the number of those that pass */
static uint32 count_passed(uint16 Service, uint32 Period_us, uint32 Packets)
{
    uint8        pkt[64];
    const uint32 len = (Service == COMMANDS) ? make_command(pkt, 24U) : SimNetwork_MakeMessage(pkt, Service, 8U);
    uint32       passed = 0U;
    uint32       i;

    IDPS_Init();
    for (i = 0U; i < Packets; i++)
    {
        if (IDPS_ProcessPacket(0x0A000001U, pkt, len)) { passed++; }
        SimNetwork.Time_ns += (uint64)Period_us * 1000ULL;
    }
    return passed;
}

static int test_idps_rates(void)
{
    static const uint32 percent[4] = { 1U, 30U, 60U, 90U };
    uint32 i;
    uint32 k;

    /* 4a. The safety chain needs a command every 10 ms. None is dropped, also with a clock of the
     *     sender that is 10 % too fast */
    CHECK(count_passed(COMMANDS, 10000U, 1000U) == 1000U, "Commands of the safety chain dropped");
    CHECK(count_passed(COMMANDS, 9000U, 1000U) == 1000U, "Commands of the safety chain dropped");

    /* 4b. For each service: at its limit every packet passes. A faster source gets one burst,
     *     and one packet for each period of the limit that has passed, whatever its own rate is */
    for (i = 0U; i < SERVICES; i++)
    {
        CHECK(count_passed(limits[i].Service, limits[i].Period_us, 1000U) == 1000U, "Packet at the limit dropped");
        for (k = 0U; k < 4U; k++)
        {
            const uint32 period = (limits[i].Period_us * percent[k]) / 100U;

            CHECK(count_passed(limits[i].Service, period, 1000U) == (20U + ((999U * period) / limits[i].Period_us)),
                  "Number of packets above the limit");
        }
    }
    return PASS;
}

/* A pair loses its entry in a full table after the time in which its own bucket is full again */
static int test_idps_command_entry(void)
{
    uint8  command[64];
    uint8  other[24];
    uint32 commandLen;
    uint32 i;

    IDPS_Init();
    SimHse_Start();
    CHECK(Csm_Init() == E_OK, "Csm_Init");
    commandLen = make_command(command, 24U);
    (void)SimNetwork_MakeMessage(other, 0x1236U, 8U);
    CHECK(IDPS_ProcessPacket(0x0A000001U, command, commandLen), "Command dropped");
    for (i = 1U; i <= 63U; i++)
    {
        CHECK(IDPS_ProcessPacket(0x0A010000U + i, other, 24U), "Tracked source dropped");
    }

    /* 4c. New sources come in every cycle. They get no entry, and no command is lost */
    for (i = 0U; i < 100U; i++)
    {
        SimNetwork.Time_ns += 10000000ULL;
        CHECK(IDPS_ProcessPacket(0x0A000001U, command, commandLen), "Command lost by packets of other sources");
        CHECK(!IDPS_ProcessPacket(0x0A020000U + i, other, 24U), "Entry of a pair that is in use replaced");
    }

    /* 4d. A silent source of commands keeps its entry for 100 ms */
    SimNetwork.Time_ns += 99999999ULL;
    CHECK(!IDPS_ProcessPacket(0x0A030000U, other, 24U), "Entry replaced before its bucket is full");
    SimNetwork.Time_ns += 1ULL;
    CHECK(IDPS_ProcessPacket(0x0A030000U, other, 24U), "Silent entry not replaced");
    CHECK(!IDPS_ProcessPacket(0x0A000001U, command, commandLen), "Command without an entry forwarded");
    return PASS;
}

/* Packets that are shorter than the header, each in a buffer of its own size, so that a read
 * behind the end is noticed. Their length field fits */
static int test_idps_short(void)
{
    uint8  pkt[24];
    uint32 size;

    for (size = 1U; size < 16U; size++)
    {
        uint8 *exact = malloc(size);
        bool   forwarded;

        CHECK(exact != NULL, "malloc");
        (void)SimNetwork_MakeMessage(pkt, 0x1234U, 8U);
        pkt[7] = (size > 8U) ? (uint8)(size - 8U) : 0U;
        (void)memcpy(exact, pkt, size);
        forwarded = IDPS_ProcessPacket(0x0A000001U, exact, size);
        free(exact);
        CHECK(!forwarded, "Packet without a complete header forwarded");
    }
    return PASS;
}

/* The fifth dropped packet of a source is reported to the safety core, and no other one */
static int test_idps_report(void)
{
    uint8         pkt[24];
    IPC_FrameType out;
    const uint32  len = SimNetwork_MakeMessage(pkt, 0x1236U, 8U);
    uint32        i;

    IDPS_Init();
    CHECK(IPC_RingBuffer_Init(IPC_CHANNEL_A53_TO_M7) == IPC_OK, "IPC Init");
    SimNetwork.Time_ns = 5000000000ULL;
    for (i = 1U; i <= 60U; i++)
    {
        CHECK(IDPS_ProcessPacket(0x0A0B0C0DU, pkt, len) == (i <= 20U), "Burst");
        CHECK(IPC_RingBuffer_Read(IPC_CHANNEL_A53_TO_M7, &out) == ((i == 25U) ? IPC_OK : IPC_E_EMPTY), "Diagnostic frame");
        if (i == 25U)
        {
            CHECK((out.FrameType == IPC_FRAME_DIAG_EVENT) && (out.PayloadLength == 4U), "Type of the diagnostic frame");
            CHECK(out.SequenceNumber == 5U, "Number of dropped packets");
            CHECK(out.Timestamp_us == 5000000U, "Time of the diagnostic frame");
            CHECK((out.Payload[0] == 0x0AU) && (out.Payload[1] == 0x0BU) &&
                  (out.Payload[2] == 0x0CU) && (out.Payload[3] == 0x0DU), "Diagnostic source address");
        }
    }
    return PASS;
}

/* Without the lock no packet passes, no counter changes, and the HSE gets no request. No call
 * leaves the lock taken */
static int test_idps_lock(void)
{
    uint8  pkt[64];
    uint32 len;
    uint32 requests;
    uint32 pass = 0U;
    uint32 drop = 0U;

    SimHse_Start();
    CHECK(Csm_Init() == E_OK, "Csm_Init");
    IDPS_Init();
    len = make_command(pkt, 24U);
    CHECK(send_in_step(pkt, len) && (SimNetwork.Locks == 0), "Command dropped, or the lock is still taken");

    requests             = SimHse.Requests;
    SimNetwork.LockFails = TRUE;
    CHECK(!send_in_step(pkt, len), "Command forwarded without the lock");
    CHECK(SimHse.Requests == requests, "Request to the HSE without the lock");
    IDPS_Init();
    IDPS_GetStats(&pass, &drop);
    CHECK((pass == 0U) && (drop == 0U), "Statistics read without the lock");
    SimNetwork.LockFails = FALSE;

    while (IDPS_ProcessPacket(0x0A000002U, pkt, len)) { }
    IDPS_GetStats(&pass, &drop);
    CHECK((pass == 21U) && (drop == 1U), "Counters changed without the lock");
    IDPS_Init();
    CHECK(SimNetwork.Locks == 0, "The lock is still taken");
    return PASS;
}

int test_idps(void)
{
    uint8  pkt[64];
    uint32 len;
    uint32 i;
    uint32 pass = 0U;
    uint32 drop = 0U;

    /* 0. The checks do not depend on IDPS_Init(): burst and limit are the same without it */
    len = SimNetwork_MakeMessage(pkt, 0x1234U, 8U);
    CHECK(IPC_RingBuffer_Init(IPC_CHANNEL_A53_TO_M7) == IPC_OK, "IPC Init");
    for (i = 0U; (i < 100U) && IDPS_ProcessPacket(0x0A000001U, pkt, len); i++) { }
    CHECK(i == 20U, "Limit without IDPS_Init()");

    /* 1. Allow-list with the service ID in network byte order */
    IDPS_Init();
    CHECK(IDPS_ProcessPacket(0x0A000001U, pkt, len), "Allowed service dropped");
    len = SimNetwork_MakeMessage(pkt, 0x3412U, 8U);
    CHECK(!IDPS_ProcessPacket(0x0A000001U, pkt, len), "Unknown service forwarded");

    /* 2. Malformed: short, wrong version, trailing second message, no source */
    len = SimNetwork_MakeMessage(pkt, 0x1234U, 8U);
    CHECK(!IDPS_ProcessPacket(0x0A000001U, pkt, 15U), "Short packet forwarded");
    CHECK(!IDPS_ProcessPacket(0x0A000001U, pkt, len + 16U), "Trailing data forwarded");
    CHECK(!IDPS_ProcessPacket(0U, pkt, len), "Source 0 forwarded");
    CHECK(!IDPS_ProcessPacket(0x0A000001U, NULL, len), "NULL forwarded");
    pkt[12] = 0x02U;
    CHECK(!IDPS_ProcessPacket(0x0A000001U, pkt, len), "Wrong protocol version forwarded");
    if (test_idps_short() != PASS) { return FAIL; }

    /* 3. AI commands need a MAC */
    if (test_idps_mac() != PASS) { return FAIL; }

    /* 4. Rate limit, and the diagnostic frame passes the check on the safety core */
    if (test_idps_rates() != PASS)         { return FAIL; }
    if (test_idps_command_entry() != PASS) { return FAIL; }
    if (test_idps_report() != PASS)        { return FAIL; }
    if (test_idps_lock() != PASS)          { return FAIL; }

    /* 5. A source has one limit for each service: a used-up service does not block another */
    IDPS_Init();
    len = SimNetwork_MakeMessage(pkt, 0x1236U, 8U);
    for (i = 0U; i < 40U; i++) { (void)IDPS_ProcessPacket(0x0A000004U, pkt, len); }
    CHECK(!IDPS_ProcessPacket(0x0A000004U, pkt, len), "Used-up service forwarded");
    len = SimNetwork_MakeMessage(pkt, 0x1234U, 8U);
    CHECK(IDPS_ProcessPacket(0x0A000004U, pkt, len), "Limit of one service blocks another");

    /* 5b. Tokens come back with time: none after 99 ms, one after 100 ms, and after an hour
     *     no more than one burst */
    len = SimNetwork_MakeMessage(pkt, 0x1236U, 8U);
    SimNetwork.Time_ns += 99000000ULL;
    CHECK(!IDPS_ProcessPacket(0x0A000004U, pkt, len), "Token before the interval is over");
    SimNetwork.Time_ns += 1000000ULL;
    CHECK(IDPS_ProcessPacket(0x0A000004U, pkt, len), "No token after 100 ms");
    CHECK(!IDPS_ProcessPacket(0x0A000004U, pkt, len), "Two tokens after 100 ms");
    SimNetwork.Time_ns += 3600000000000ULL;
    for (i = 0U; (i < 100U) && IDPS_ProcessPacket(0x0A000004U, pkt, len); i++) { }
    CHECK(i == 20U, "Not exactly one burst after an hour");

    /* 6. 64 pairs of source and service fill the table. A new source is dropped, a known one
     *    is still served */
    IDPS_Init();
    for (i = 1U; i <= 64U; i++)
    {
        CHECK(IDPS_ProcessPacket(0x0A010000U + i, pkt, len), "Tracked source dropped");
    }
    CHECK(!IDPS_ProcessPacket(0x0A020000U, pkt, len), "Source without a limit forwarded");
    CHECK(IDPS_ProcessPacket(0x0A010001U, pkt, len), "Known source dropped with a full table");

    /* 6b. A pair gives its entry away only when its bucket is full again, 2 s after its last
     *     refill. One nanosecond earlier it keeps it */
    SimNetwork.Time_ns += 1000000000ULL;
    CHECK(IDPS_ProcessPacket(0x0A010001U, pkt, len), "Known source dropped after a second");
    SimNetwork.Time_ns += 999999999ULL;
    CHECK(!IDPS_ProcessPacket(0x0A020000U, pkt, len), "Entry replaced before its bucket is full");
    SimNetwork.Time_ns += 1ULL;
    CHECK(IDPS_ProcessPacket(0x0A020000U, pkt, len), "New source dropped although entries are silent");
    IDPS_GetStats(&pass, &drop);
    CHECK((pass == 67U) && (drop == 0U), "Packets of the replaced entry are not counted");

    /* 6a. A pair that has an entry keeps it, although one in front of it is free to be used
     *     again: after its burst it gets ten tokens in a second, and no new burst */
    IDPS_Init();
    CHECK(IDPS_ProcessPacket(0x0A010001U, pkt, len), "Tracked source dropped");
    SimNetwork.Time_ns += 1000000000ULL;
    while (IDPS_ProcessPacket(0x0A010002U, pkt, len)) { }
    SimNetwork.Time_ns += 1000000000ULL;
    for (i = 0U; (i < 100U) && IDPS_ProcessPacket(0x0A010002U, pkt, len); i++) { }
    CHECK(i == 10U, "Limit lifted by the entry of another source");

    /* 6c. Only the entry that has been silent long enough is replaced, wherever it is in the
     *     table. Its pair comes back with one burst, as if it had kept the entry */
    IDPS_Init();
    for (i = 1U; i <= 64U; i++)
    {
        SimNetwork.Time_ns += 1000000ULL;
        CHECK(IDPS_ProcessPacket(0x0A010000U + i, pkt, len), "Tracked source dropped");
    }
    for (i = 0U; i < 19U; i++)
    {
        CHECK(IDPS_ProcessPacket(0x0A010008U, pkt, len), "Burst of a tracked source");
    }
    CHECK(!IDPS_ProcessPacket(0x0A010008U, pkt, len), "Burst longer than 20 packets");
    SimNetwork.Time_ns += 1900000000ULL;
    for (i = 1U; i <= 64U; i++)
    {
        if (i != 8U)
        {
            CHECK(IDPS_ProcessPacket(0x0A010000U + i, pkt, len), "Tracked source dropped");
        }
    }
    SimNetwork.Time_ns += 44000000ULL;   /* 2 s after the first packet of 0x0A010008 */
    CHECK(IDPS_ProcessPacket(0x0A020000U, pkt, len), "Silent entry not replaced");
    CHECK(!IDPS_ProcessPacket(0x0A020001U, pkt, len), "A second entry replaced too early");
    CHECK(!IDPS_ProcessPacket(0x0A010008U, pkt, len), "0x0A010008 still has an entry");
    IDPS_GetStats(&pass, &drop);
    CHECK((pass == 147U) && (drop == 1U), "Dropped packets of the replaced entry are not counted");
    SimNetwork.Time_ns += 2000000000ULL;
    for (i = 0U; (i < 100U) && IDPS_ProcessPacket(0x0A010008U, pkt, len); i++) { }
    CHECK(i == 20U, "Not exactly one burst after the return");

    /* 6d. While the clock fails or stands before the last refill, nothing is refilled and
     *     nothing is replaced: the limit stays in force */
    IDPS_Init();
    for (i = 1U; i <= 64U; i++)
    {
        CHECK(IDPS_ProcessPacket(0x0A010000U + i, pkt, len), "Tracked source dropped");
    }
    SimNetwork.ClockFails = TRUE;
    for (i = 0U; (i < 100U) && IDPS_ProcessPacket(0x0A010001U, pkt, len); i++) { }
    CHECK(i == 19U, "Bucket refilled without a clock");
    CHECK(!IDPS_ProcessPacket(0x0A020000U, pkt, len), "Entry replaced without a clock");
    SimNetwork.ClockFails = FALSE;
    SimNetwork.Time_ns -= 500000000ULL;
    CHECK(!IDPS_ProcessPacket(0x0A010001U, pkt, len), "Bucket refilled by a clock set back");
    CHECK(!IDPS_ProcessPacket(0x0A020000U, pkt, len), "Entry replaced by a clock set back");
    SimNetwork.Time_ns += 600000000ULL;
    CHECK(IDPS_ProcessPacket(0x0A010001U, pkt, len), "No token after the clock has returned");

    /* 6e. An entry that is made without a clock starts with one burst, and is filled as soon as
     *     the clock works */
    IDPS_Init();
    SimNetwork.ClockFails = TRUE;
    for (i = 0U; (i < 100U) && IDPS_ProcessPacket(0x0A010001U, pkt, len); i++) { }
    CHECK(i == 20U, "Not exactly one burst without a clock");
    SimNetwork.ClockFails = FALSE;
    CHECK(IDPS_ProcessPacket(0x0A010001U, pkt, len), "No token after the clock has returned");

    /* 7. Statistics need both pointers. A new start clears them */
    IDPS_Init();
    for (i = 1U; i <= 64U; i++)
    {
        CHECK(IDPS_ProcessPacket(0x0A010000U + i, pkt, len), "Tracked source dropped");
    }
    CHECK(IDPS_ProcessPacket(0x0A010001U, pkt, len), "Known source dropped");
    pass = 1234U;
    drop = 1234U;
    IDPS_GetStats(NULL, &drop);
    IDPS_GetStats(&pass, NULL);
    CHECK((pass == 1234U) && (drop == 1234U), "Statistics written despite a NULL pointer");
    IDPS_GetStats(&pass, &drop);
    CHECK((pass == 65U) && (drop == 0U), "Statistics of 64 sources");

    printf("PASS: IDPS firewall (byte order, MAC, length, rate limit)\n");
    return PASS;
}
