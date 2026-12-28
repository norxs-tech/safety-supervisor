/**
 * =====================================================================================
 * @file        app_idps.c
 * @brief       SOME/IP firewall library for the Cortex-A53: allow-list, rate limit and
 *              message authentication (UN R155, 7.3.7).
 *
 *              Architecture:
 *              ─────────────────────────────────────────────────────────────────────
 *              ┌──────────────────────────────────────────────────────────┐
 *              │  Network process of the integrator (POSIX, Cortex-A53)   │
 *              │                                                          │
 *              │           ┌─────────────────────┐                        │
 *              │           │  SOME/IP header     │  one message, its      │
 *              │           │                     │  length and version    │
 *              │           └──────────┬──────────┘                        │
 *              │           ┌──────────▼──────────┐                        │
 *              │           │  Service allow-list │                        │
 *              │           └──────────┬──────────┘                        │
 *              │           ┌──────────▼──────────┐                        │
 *              │           │  Token bucket       │  per source IP and     │
 *              │           │                     │  service ID            │
 *              │           └──────────┬──────────┘                        │
 *              │           ┌──────────▼──────────┐                        │
 *              │           │  Csm_MacVerify()    │  AI commands only,     │
 *              │           │                     │  CMAC-AES in the HSE   │
 *              │           └──────────┬──────────┘                        │
 *              │                      ▼ true: forward to the M7           │
 *              └──────────────────────────────────────────────────────────┘
 *
 *              Token Bucket Algorithm:
 *                Each pair of source and service has a bucket of its own, with
 *                IDPS_MAX_BURST_TOKENS tokens at the start. A packet takes one token. One
 *                token comes back in each token period of the service: 100 ms, and 5 ms for
 *                the AI commands, because the safety core needs one of them every 10 ms.
 *                Packet arriving to empty bucket → DROP. The fifth dropped packet of a
 *                pair is reported to the safety core.
 *                A pair that has been silent until its bucket is full again gives its
 *                entry to a new pair when the table is full.
 *
 * @project     Autonomous Safety-Supervisor Gateway (SEooC)
 * @standards   UN R155, ISO/SAE 21434
 * @author      norxs-lab
 * @copyright   (c) 2026 norxs Technology LLC. All rights reserved.
 *              Contact: contact@norxs.com | https://www.norxs.com/
 * @license     SPDX-License-Identifier: LicenseRef-norxs-RI-1.0
 * =====================================================================================
 */

/* QNX POSIX includes */
#include <stdint.h>
#include <stdbool.h>
#include <time.h>
#include <pthread.h>

/* Project includes */
#include "Platform_Types.h"
#include "IPC_RingBuffer.h"
#include "Csm.h"
#include "app_idps.h"

/*=====================================================================================
 * IDPS Configuration
 *====================================================================================*/
#define IDPS_MAX_TRACKED_SOURCES    (64U)   /**< Max concurrent tracked IP sources     */
#define IDPS_MAX_BURST_TOKENS       (20U)   /**< Maximum burst before rate limiting    */
#define IDPS_DEM_EVENT_THRESHOLD    (5U)    /**< Drops before reporting security event */

/*=====================================================================================
 * SOME/IP header: position of the fields that are checked, most significant byte first
 *====================================================================================*/
#define IDPS_SOMEIP_HEADER_BYTES    (16U)
#define IDPS_SOMEIP_SERVICE_POS     (0U)    /**< Service ID, 2 bytes                   */
#define IDPS_SOMEIP_LENGTH_POS      (4U)    /**< Length, 4 bytes                       */
#define IDPS_SOMEIP_VERSION_POS     (12U)   /**< Protocol version, 1 byte              */
#define IDPS_SOMEIP_LENGTH_FROM     (8U)    /**< First byte that the length counts     */
#define IDPS_SOMEIP_VERSION         (0x01U)

/*=====================================================================================
 * SOME/IP services that may pass (allow-list per UN R155, 7.3.4)
 *====================================================================================*/
typedef struct
{
    uint16_t service_id;        /**< SOME/IP service ID                                */
    bool     requires_mac;      /**< The payload ends with a CMAC                      */
    uint64_t token_period_ns;   /**< One token comes back in this time [ns]            */
} IDPS_ServiceType;

static const IDPS_ServiceType IDPS_Services[] = {
    /* Vehicle Dynamics Service */
    { .service_id = 0x1234U, .requires_mac = false, .token_period_ns = 100000000ULL },
    /* AI Command Distribution Service. The limit is twice the rate of the safety chain, so
     * jitter and the tolerance of two clocks do not stop a command */
    { .service_id = 0x1235U, .requires_mac = true,  .token_period_ns = 5000000ULL },
    /* Sensor Aggregation Service */
    { .service_id = 0x1236U, .requires_mac = false, .token_period_ns = 100000000ULL },
    /* Diagnostics Service (UDS over SOME/IP) */
    { .service_id = 0x1237U, .requires_mac = false, .token_period_ns = 100000000ULL },
    /* OTA Management Service */
    { .service_id = 0x1238U, .requires_mac = false, .token_period_ns = 100000000ULL }
};

/*=====================================================================================
 * Token Bucket Entry
 *====================================================================================*/
typedef struct
{
    uint32_t  src_ip;                   /**< Source IP (IPv4)                          */
    const IDPS_ServiceType * service;   /**< Entry of IDPS_Services, NULL = unused     */
    uint32_t  tokens;                   /**< Current token count                       */
    uint64_t  last_refill_ns;           /**< Time up to which tokens came back [ns]    */
    uint32_t  drop_count;               /**< Total packets dropped for this source     */
    uint32_t  pass_count;               /**< Total packets passed for this source      */
} IDPS_TokenBucketEntry;

/*=====================================================================================
 * IDPS State
 *====================================================================================*/
static IDPS_TokenBucketEntry IDPS_Buckets[IDPS_MAX_TRACKED_SOURCES];
static pthread_mutex_t       IDPS_BucketMutex = PTHREAD_MUTEX_INITIALIZER;
static uint32_t              IDPS_ReplacedPassCount;   /**< Passed packets of replaced entries */
static uint32_t              IDPS_ReplacedDropCount;   /**< Dropped packets of replaced entries */

/*=====================================================================================
 * Internal: Get current monotonic timestamp in nanoseconds, 0 if the clock fails
 *====================================================================================*/
static uint64_t IDPS_GetTimestampNs(void)
{
    struct timespec ts     = { 0 };
    uint64_t        now_ns = 0ULL;

    if (clock_gettime(CLOCK_MONOTONIC, &ts) == 0)
    {
        now_ns = ((uint64_t)ts.tv_sec * 1000000000ULL) + (uint64_t)ts.tv_nsec;
    }

    return now_ns;
}

/*=====================================================================================
 * Internal: Time since the last refill. Without a usable clock no time passes: no bucket
 *  is refilled and no entry is replaced, so the limit stays in force.
 *====================================================================================*/
static uint64_t IDPS_GetSilenceNs(
    const IDPS_TokenBucketEntry * const bucket,
    uint64_t                            now_ns)
{
    uint64_t silence_ns = 0ULL;

    if (now_ns > bucket->last_refill_ns)
    {
        silence_ns = now_ns - bucket->last_refill_ns;
    }

    return silence_ns;
}

/*=====================================================================================
 * Internal: TRUE if the entry is free, or has been silent for the time in which an empty
 *  bucket is full again. Such an entry does not differ from a new one, so replacing it does
 *  not lift the limit of its pair.
 *====================================================================================*/
static bool IDPS_IsReplaceable(
    const IDPS_TokenBucketEntry * const bucket,
    uint64_t                            now_ns)
{
    bool replaceable = true;

    if (bucket->service != NULL)
    {
        if (IDPS_GetSilenceNs(bucket, now_ns) <
            ((uint64_t)IDPS_MAX_BURST_TOKENS * bucket->service->token_period_ns))
        {
            replaceable = false;
        }
    }

    return replaceable;
}

/*=====================================================================================
 * Internal: Find or allocate token bucket for a pair of source and service
 *  A new pair receives an entry that is free or has been silent until its bucket was full
 *  again. NULL if there is none.
 *====================================================================================*/
static IDPS_TokenBucketEntry * IDPS_GetBucket(
    uint32_t                       src_ip,
    const IDPS_ServiceType * const service,
    uint64_t                       now_ns)
{
    uint32_t i;
    uint32_t candidate = IDPS_MAX_TRACKED_SOURCES; /* Sentinel */
    IDPS_TokenBucketEntry * found = NULL;

    for (i = 0U; i < IDPS_MAX_TRACKED_SOURCES; i++)
    {
        if ((IDPS_Buckets[i].src_ip  == src_ip) &&
            (IDPS_Buckets[i].service == service))
        {
            found = &IDPS_Buckets[i];
            break;
        }

        if (IDPS_IsReplaceable(&IDPS_Buckets[i], now_ns))
        {
            candidate = i;
        }
    }

    if ((found == NULL) && (candidate < IDPS_MAX_TRACKED_SOURCES))
    {
        found = &IDPS_Buckets[candidate];

        /* The statistics keep the packets of a replaced entry. Both counts of a free one are 0 */
        IDPS_ReplacedPassCount += found->pass_count;
        IDPS_ReplacedDropCount += found->drop_count;

        found->src_ip         = src_ip;
        found->service        = service;
        found->tokens         = IDPS_MAX_BURST_TOKENS;
        found->last_refill_ns = now_ns;
        found->drop_count     = 0U;
        found->pass_count     = 0U;
    }

    return found;
}

/*=====================================================================================
 * Internal: Refill tokens based on elapsed time (token bucket algorithm)
 *  The part of a period that is left over counts for the next token. Without it, a source
 *  whose packets do not come in step with the period would get less than its limit.
 *====================================================================================*/
static void IDPS_RefillTokens(IDPS_TokenBucketEntry * const bucket, uint64_t now_ns)
{
    const uint64_t period_ns = bucket->service->token_period_ns;
    const uint64_t periods   = IDPS_GetSilenceNs(bucket, now_ns) / period_ns;

    if (periods < (uint64_t)(IDPS_MAX_BURST_TOKENS - bucket->tokens))
    {
        bucket->tokens += (uint32_t)periods;
    }
    else
    {
        bucket->tokens = IDPS_MAX_BURST_TOKENS;
    }

    bucket->last_refill_ns += periods * period_ns;
}

/*=====================================================================================
 * Internal: Entry of the allow-list, NULL for an unknown service
 *====================================================================================*/
static const IDPS_ServiceType * IDPS_FindService(uint16_t service_id)
{
    const IDPS_ServiceType * found = NULL;
    uint32_t                 i;

    for (i = 0U; i < (uint32_t)(sizeof(IDPS_Services) / sizeof(IDPS_Services[0])); i++)
    {
        if (IDPS_Services[i].service_id == service_id)
        {
            found = &IDPS_Services[i];
        }
    }

    return found;
}

/*=====================================================================================
 * Internal: MAC Verification via HSE (CSM layer)
 *  The payload ends with an 8-byte CMAC-AES-128 tag. A payload that is too short to
 *  hold data and a tag is rejected: only services that require a MAC come here.
 *====================================================================================*/
static bool IDPS_VerifyMac(
    const uint8_t * const payload,
    uint32_t              payload_len)
{
    bool result = false;

    if (payload_len > CSM_CMAC_TRUNCATED_BYTES)
    {
        const uint32_t data_len = payload_len - CSM_CMAC_TRUNCATED_BYTES;

        if (Csm_MacVerify(CSM_KEYID_IPC_MAC_KEY, payload, data_len,
                          &payload[data_len], CSM_CMAC_TRUNCATED_BYTES) == CRYPTO_E_OK)
        {
            result = true;
        }
    }

    return result;
}

/*=====================================================================================
 * Internal: Checks of the SOME/IP header. Returns the entry of the allow-list, NULL for a
 *  datagram that may not pass. It holds exactly one message: a second one behind the first
 *  would pass without any check.
 *====================================================================================*/
static const IDPS_ServiceType * IDPS_CheckHeader(
    const uint8_t * const pkt_data,
    uint32_t              pkt_len)
{
    const IDPS_ServiceType * service = NULL;

    if ((pkt_data != NULL) && (pkt_len >= IDPS_SOMEIP_HEADER_BYTES))
    {
        const uint8_t * const length_field  = &pkt_data[IDPS_SOMEIP_LENGTH_POS];
        const uint8_t * const service_field = &pkt_data[IDPS_SOMEIP_SERVICE_POS];
        const uint32_t        length        = ((uint32_t)length_field[0U] << 24U) | ((uint32_t)length_field[1U] << 16U) |
                                              ((uint32_t)length_field[2U] << 8U)  |  (uint32_t)length_field[3U];
        const uint32_t        service_id    = ((uint32_t)service_field[0U] << 8U) |  (uint32_t)service_field[1U];

        if ((length == (pkt_len - IDPS_SOMEIP_LENGTH_FROM)) &&
            (pkt_data[IDPS_SOMEIP_VERSION_POS] == IDPS_SOMEIP_VERSION))
        {
            service = IDPS_FindService((uint16_t)service_id);
        }
    }

    return service;
}

/*=====================================================================================
 * Internal: Report a source above its limit to the safety core
 *====================================================================================*/
static void IDPS_ReportSource(uint32_t src_ip, uint32_t drop_count, uint64_t now_ns)
{
    IPC_FrameType frame = { 0 };

    frame.Magic          = IPC_MAGIC_HEADER;
    frame.FrameType      = IPC_FRAME_DIAG_EVENT;
    frame.SequenceNumber = drop_count;
    frame.PayloadLength  = 4U;
    frame.Timestamp_us   = (uint32_t)(now_ns / 1000ULL);
    frame.Payload[0U]    = (uint8_t)(src_ip >> 24U);
    frame.Payload[1U]    = (uint8_t)(src_ip >> 16U);
    frame.Payload[2U]    = (uint8_t)(src_ip >> 8U);
    frame.Payload[3U]    = (uint8_t)(src_ip & 0xFFU);

    /* Without protection the receiver rejects the frame */
    if (IPC_RingBuffer_ProtectFrame(IPC_CHANNEL_A53_TO_M7, &frame) == IPC_OK)
    {
        (void)IPC_RingBuffer_Write(IPC_CHANNEL_A53_TO_M7, &frame);
    }
}

/*=====================================================================================
 * Internal: Rate limit of a source and a service. Without the lock no token is taken, and the
 *  packet does not pass.
 *====================================================================================*/
static bool IDPS_TakeToken(uint32_t src_ip, const IDPS_ServiceType * const service)
{
    bool                    taken = false;
    IDPS_TokenBucketEntry * bucket;
    uint64_t                now_ns;

    if (pthread_mutex_lock(&IDPS_BucketMutex) == 0)
    {
        now_ns = IDPS_GetTimestampNs();
        bucket = IDPS_GetBucket(src_ip, service, now_ns);

        if (bucket != NULL)
        {
            IDPS_RefillTokens(bucket, now_ns);

            if (bucket->tokens > 0U)
            {
                bucket->tokens--;
                bucket->pass_count++;
                taken = true;
            }
            else
            {
                bucket->drop_count++;

                if (bucket->drop_count == IDPS_DEM_EVENT_THRESHOLD)
                {
                    IDPS_ReportSource(src_ip, bucket->drop_count, now_ns);
                }
            }
        }
        (void)pthread_mutex_unlock(&IDPS_BucketMutex);
    }

    return taken;
}

/*=====================================================================================
 * IDPS_ProcessPacket: called for each received datagram of the SOME/IP stack
 *  The order of the checks keeps a flood of packets away from the HSE: only a command inside
 *  the limit of its source gets there.
 *====================================================================================*/
bool IDPS_ProcessPacket(
    uint32_t              src_ip,
    const uint8_t * const pkt_data,
    uint32_t              pkt_len)
{
    bool                           forward = false;
    const IDPS_ServiceType * const service = IDPS_CheckHeader(pkt_data, pkt_len);

    /* 0.0.0.0 is no address of a sender */
    if ((service != NULL) && (src_ip != 0U))
    {
        forward = IDPS_TakeToken(src_ip, service);

        if (forward && service->requires_mac)
        {
            forward = IDPS_VerifyMac(&pkt_data[IDPS_SOMEIP_HEADER_BYTES], pkt_len - IDPS_SOMEIP_HEADER_BYTES);
        }
    }

    return forward;
}

/*=====================================================================================
 * IDPS_Init: Initialize IDPS module
 *====================================================================================*/
void IDPS_Init(void)
{
    static const IDPS_TokenBucketEntry unused = { 0 };
    uint32_t i;

    if (pthread_mutex_lock(&IDPS_BucketMutex) == 0)
    {
        for (i = 0U; i < IDPS_MAX_TRACKED_SOURCES; i++)
        {
            IDPS_Buckets[i] = unused;
        }
        IDPS_ReplacedPassCount = 0U;
        IDPS_ReplacedDropCount = 0U;
        (void)pthread_mutex_unlock(&IDPS_BucketMutex);
    }
}

/*=====================================================================================
 * IDPS_GetStats: Query per-source statistics (for UDS diagnostics)
 *====================================================================================*/
void IDPS_GetStats(uint32_t * const total_pass, uint32_t * const total_drop)
{
    uint32_t i;

    if ((total_pass != NULL) && (total_drop != NULL))
    {
        if (pthread_mutex_lock(&IDPS_BucketMutex) == 0)
        {
            *total_pass = IDPS_ReplacedPassCount;
            *total_drop = IDPS_ReplacedDropCount;
            for (i = 0U; i < IDPS_MAX_TRACKED_SOURCES; i++) /* Both counts of a free entry are 0 */
            {
                *total_pass += IDPS_Buckets[i].pass_count;
                *total_drop += IDPS_Buckets[i].drop_count;
            }
            (void)pthread_mutex_unlock(&IDPS_BucketMutex);
        }
    }
}
