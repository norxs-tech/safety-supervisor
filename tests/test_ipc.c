/**
 * =====================================================================================
 * @file        test_ipc.c
 * @brief       Ring buffer between the cores: round-trip, corrupted, repeated and foreign frames,
 *              empty and full ring, bad arguments.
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
#include "sim_core.h"
#include "IPC_RingBuffer.h"

/* Private in the product (IPC_RingBuffer.c) */
extern volatile IPC_RingBufferType IPC_Buffers[IPC_NUM_CHANNELS];

/*=====================================================================================
 * ipc: flipped bits in the indices
 *====================================================================================*/
static IPC_ReturnType put(uint32 Number)
{
    IPC_FrameType frame = { .Magic = IPC_MAGIC_HEADER, .SequenceNumber = Number };

    return (IPC_RingBuffer_ProtectFrame(IPC_CHANNEL_M7_TO_A53, &frame) == IPC_OK)
        ? IPC_RingBuffer_Write(IPC_CHANNEL_M7_TO_A53, &frame) : IPC_E_PARAM;
}

static int test_ipc_indices(void)
{
    volatile IPC_RingBufferType * const ring = &IPC_Buffers[IPC_CHANNEL_M7_TO_A53];
    IPC_FrameType  out;
    IPC_ReturnType result;
    uint32         last;
    uint32         bit;
    uint32         n;

    /* Three frames wait, and every slot has had an old one before. Then a bit of an index flips.
     *    No old frame and no frame twice; the ring is empty after 17 reads at most, and the second
     *    new frame is in step again */
    for (bit = 0U; bit < 64U; bit++)
    {
        CHECK(IPC_RingBuffer_Init(IPC_CHANNEL_M7_TO_A53) == IPC_OK, "IPC Init");
        for (n = 1U; n <= 20U; n++)
        {
            CHECK(put(n) == IPC_OK, "Write");
            CHECK(IPC_RingBuffer_Read(IPC_CHANNEL_M7_TO_A53, &out) == IPC_OK, "Read");
        }
        for (n = 21U; n <= 23U; n++) { CHECK(put(n) == IPC_OK, "Write"); }

        if (bit < 32U) { ring->WriteIdx ^= (1UL << bit); }
        else           { ring->ReadIdx ^= (1UL << (bit - 32U)); }
        n = ring->WriteIdx - ring->ReadIdx;
        CHECK(IPC_RingBuffer_GetCount(IPC_CHANNEL_M7_TO_A53) == ((n > IPC_RING_BUFFER_SIZE) ? IPC_RING_BUFFER_SIZE : n),
              "Count after a flipped bit in an index");
        CHECK((IPC_RingBuffer_Read(IPC_CHANNEL_M7_TO_A53, &out) == IPC_E_INDEX) == (n > IPC_RING_BUFFER_SIZE),
              "Impossible distance of the indices");

        last   = 20U;
        result = IPC_OK;
        for (n = 0U; (n < 17U) && (result != IPC_E_EMPTY); n++)
        {
            result = IPC_RingBuffer_Read(IPC_CHANNEL_M7_TO_A53, &out);
            if (result == IPC_OK)
            {
                CHECK((out.SequenceNumber > last) && (out.SequenceNumber <= 23U), "Old frame accepted");
                last = out.SequenceNumber;
            }
        }
        CHECK(result == IPC_E_EMPTY, "Ring not empty after a flipped bit in an index");
        CHECK((put(24U) == IPC_OK) && (put(25U) == IPC_OK), "Ring blocked after a flipped bit in an index");
        (void)IPC_RingBuffer_Read(IPC_CHANNEL_M7_TO_A53, &out);
        CHECK(IPC_RingBuffer_Read(IPC_CHANNEL_M7_TO_A53, &out) == IPC_OK, "Channel not in step again");
        CHECK(out.SequenceNumber == 25U, "Wrong frame after a flipped bit in an index");
    }
    return PASS;
}

/*=====================================================================================
 * ipc: order of the data cache and the indices
 *====================================================================================*/
static boolean is_call(uint32 Number, boolean Clean, const volatile void *Start, uint32 Bytes, uint32 Watched)
{
    const SimCore_CacheCallType * const call = &SimCore.Cache[Number];

    return ((call->Clean == Clean) && (call->Start == Start) && (call->Bytes == Bytes) && (call->Watched == Watched))
        ? TRUE : FALSE;
}

static int test_ipc_cache(void)
{
    volatile IPC_RingBufferType * const ring = &IPC_Buffers[IPC_CHANNEL_M7_TO_A53];
    IPC_FrameType out;

    /* 1. The other core sees the zeros of the start */
    SimCore_Start();
    CHECK(IPC_RingBuffer_Init(IPC_CHANNEL_M7_TO_A53) == IPC_OK, "IPC Init");
    CHECK(is_call(0U, TRUE, ring, (uint32)sizeof(IPC_RingBufferType), 0U) == TRUE, "Start not written back");
    CHECK(SimCore.CacheCalls == 1U, "Calls for the cache at the start");

    /* 2. The frame is in the memory before the index moves */
    CHECK((put(1U) == IPC_OK) && (put(2U) == IPC_OK), "Write");
    SimCore_Start();
    SimCore.Watched = &ring->WriteIdx;
    CHECK(put(3U) == IPC_OK, "Write");
    CHECK(is_call(0U, TRUE, &ring->Slots[2], (uint32)sizeof(IPC_FrameType), 2U) == TRUE, "Frame written back too late");
    CHECK((SimCore.CacheCalls == 1U) && (ring->WriteIdx == 3U), "Calls for the cache during a write");

    /* 3. The old content of the lines is dropped before the read. The mark is in the memory before
     *    the index moves */
    SimCore_Start();
    SimCore.Watched = &ring->ReadIdx;
    CHECK(IPC_RingBuffer_Read(IPC_CHANNEL_M7_TO_A53, &out) == IPC_OK, "Read");
    CHECK(is_call(0U, FALSE, &ring->Slots[0], (uint32)sizeof(IPC_FrameType), 0U) == TRUE, "Old lines not dropped");
    CHECK(is_call(1U, TRUE, &ring->Slots[0], (uint32)sizeof(IPC_FrameType), 0U) == TRUE, "Mark written back too late");
    CHECK((SimCore.CacheCalls == 2U) && (ring->ReadIdx == 1U), "Calls for the cache during a read");
    return PASS;
}

/*=====================================================================================
 * ipc: full round-trip via ProtectFrame, empty / full boundary behavior
 *====================================================================================*/
int test_ipc(void)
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

    /* 2b. A corrupted payload is rejected, removed, and does not block the channel. The frame
     *     behind it is accepted */
    frame.SequenceNumber = 2U;
    CHECK(IPC_RingBuffer_ProtectFrame(IPC_CHANNEL_M7_TO_A53, &frame) == IPC_OK, "Protect #2");
    frame.Payload[40] ^= 0x01U;
    CHECK(IPC_RingBuffer_Write(IPC_CHANNEL_M7_TO_A53, &frame) == IPC_OK, "Write #2");
    frame.Payload[40] ^= 0x01U;
    frame.SequenceNumber = 3U;
    CHECK(IPC_RingBuffer_ProtectFrame(IPC_CHANNEL_M7_TO_A53, &frame) == IPC_OK, "Protect #3");
    CHECK(IPC_RingBuffer_Write(IPC_CHANNEL_M7_TO_A53, &frame) == IPC_OK, "Write #3");
    CHECK(IPC_RingBuffer_Read(IPC_CHANNEL_M7_TO_A53, &out) == IPC_E_CRC,
          "Corrupted payload accepted");
    CHECK(IPC_RingBuffer_Read(IPC_CHANNEL_M7_TO_A53, &out) == IPC_OK,
          "Channel blocked after a corrupted frame");
    CHECK(out.SequenceNumber == 3U, "Wrong frame after a corrupted one");

    /* 2c. Two lost frames are reported with the next one, and the one behind it is in step
     *     again. A replayed frame is reported, a frame of the other channel is rejected */
    for (n = 4U; n <= 7U; n++)
    {
        frame.SequenceNumber = n;
        CHECK(IPC_RingBuffer_ProtectFrame(IPC_CHANNEL_M7_TO_A53, &frame) == IPC_OK, "Protect after a gap");
        if (n >= 6U) { CHECK(IPC_RingBuffer_Write(IPC_CHANNEL_M7_TO_A53, &frame) == IPC_OK, "Write after a gap"); }
    }
    CHECK(IPC_RingBuffer_Read(IPC_CHANNEL_M7_TO_A53, &out) == IPC_E_SEQUENCE, "Two lost frames not reported");
    CHECK(IPC_RingBuffer_Read(IPC_CHANNEL_M7_TO_A53, &out) == IPC_OK, "Channel not in step again");
    CHECK(out.SequenceNumber == 7U, "Wrong frame after a gap");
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

    /* 2e. Neither is a frame that was protected with a wrong magic word, so that the CRC and
     *     the counter are right */
    frame.Magic = IPC_MAGIC_HEADER ^ 1U;
    CHECK(IPC_RingBuffer_ProtectFrame(IPC_CHANNEL_M7_TO_A53, &frame) == IPC_OK, "Protect wrong magic");
    CHECK(IPC_RingBuffer_Write(IPC_CHANNEL_M7_TO_A53, &frame) == IPC_OK, "Write wrong magic");
    CHECK(IPC_RingBuffer_Read(IPC_CHANNEL_M7_TO_A53, &out) == IPC_E_CRC, "Protected frame with a wrong magic accepted");
    frame.Magic = IPC_MAGIC_HEADER;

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
    CHECK(IPC_RingBuffer_Write(IPC_NUM_CHANNELS, &frame) == IPC_E_PARAM,
          "Write accepted bad channel");
    CHECK(IPC_RingBuffer_Read(IPC_NUM_CHANNELS, &out) == IPC_E_PARAM,
          "Read accepted bad channel");
    CHECK(IPC_RingBuffer_Read(IPC_CHANNEL_M7_TO_A53, NULL_PTR) == IPC_E_PARAM,
          "Read accepted NULL frame");
    CHECK(IPC_RingBuffer_GetCount(IPC_CHANNEL_M7_TO_A53) == IPC_RING_BUFFER_SIZE,
          "Refused read has consumed a frame");
    CHECK(IPC_RingBuffer_GetCount(IPC_NUM_CHANNELS) == 0U, "GetCount of a bad channel");
    CHECK(IPC_RingBuffer_ProtectFrame(IPC_NUM_CHANNELS, &frame) == IPC_E_PARAM,
          "ProtectFrame accepted bad channel");
    CHECK(IPC_RingBuffer_ProtectFrame(IPC_CHANNEL_M7_TO_A53, NULL_PTR) == IPC_E_PARAM,
          "ProtectFrame accepted NULL frame");

    /* 5. Flipped bits in the indices */
    if (test_ipc_indices() != PASS) { return FAIL; }

    /* 6. A new start leaves nothing of the old frames in the shared memory */
    for (n = 0U; n < sizeof(IPC_RingBufferType); n++)
    {
        ((volatile uint8 *)&IPC_Buffers[IPC_CHANNEL_M7_TO_A53])[n] = 0xA5U;
    }
    CHECK(IPC_RingBuffer_Init(IPC_CHANNEL_M7_TO_A53) == IPC_OK, "New start");
    for (n = 0U; n < sizeof(IPC_RingBufferType); n++)
    {
        CHECK(((const volatile uint8 *)&IPC_Buffers[IPC_CHANNEL_M7_TO_A53])[n] == 0U, "Old frame left in the memory");
    }

    /* 7. Data cache */
    if (test_ipc_cache() != PASS) { return FAIL; }

    printf("PASS: IPC RingBuffer (round-trip, corruption, replay, empty, full, params)\n");
    return PASS;
}
