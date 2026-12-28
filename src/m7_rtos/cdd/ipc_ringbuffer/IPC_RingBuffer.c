/**
 * =====================================================================================
 * @file        IPC_RingBuffer.c
 * @brief       Shared SRAM IPC Ring Buffer: CDD Implementation
 *              One producer and one consumer for each channel, without a lock. The producer
 *              is the only writer of WriteIdx and the consumer the only writer of ReadIdx.
 *              One aligned store of a word is enough for each of them: the other core reads
 *              the old or the new index, never a mix. Barriers keep the order of the slot
 *              and its index.
 *              The consumer marks a slot that it has read. After a flipped bit in one of the
 *              indices it finds marked slots or a distance that is not possible, and no old
 *              frame is taken for a new one. A flipped bit in the shared memory costs one
 *              frame at most.
 *              The shared memory is not cached. The maintenance of the cache keeps the frames
 *              right also with an MPU map of the integrator in which it is.
 * @project     Autonomous Safety-Supervisor Gateway (SEooC)
 * @standards   ISO 26262-6 ASIL D, AUTOSAR R25-11 SWS_CDD
 * @author      norxs-lab
 * @copyright   (c) 2026 norxs Technology LLC. All rights reserved.
 *              Contact: contact@norxs.com | https://www.norxs.com/
 * @license     SPDX-License-Identifier: LicenseRef-norxs-RI-1.0
 * =====================================================================================
 */

#include "IPC_RingBuffer.h"
#include "E2E.h"
#include "Os.h"

/*=====================================================================================
 * Memory barriers. The unit tests run on one thread, there the compiler is enough
 *====================================================================================*/
#ifdef UNIT_TEST_BUILD
#define IPC_DSB()   __asm volatile ("" ::: "memory")
#define IPC_DMB()   __asm volatile ("" ::: "memory")
#else
#define IPC_DSB()   __asm volatile ("dsb 0xF" ::: "memory")
#define IPC_DMB()   __asm volatile ("dmb 0xF" ::: "memory")
#endif
/* Compiler barrier: prevent reordering across this point */
#define IPC_COMPILER_BARRIER()  __asm volatile ("" ::: "memory")

/*=====================================================================================
 * Shared SRAM Ring Buffer Instances (one per channel)
 * Placed in .shared_sram section, visible to both A53 and M7 cores.
 * MPU on M7 grants read-write to this region; A53 MMU maps same physical address.
 *====================================================================================*/
#define IPC_START_SEC_VAR_SHARED
#include "MemMap.h"

STATIC_TESTABLE volatile IPC_RingBufferType IPC_Buffers[IPC_NUM_CHANNELS] SHARED_SRAM_ATTR;

#define IPC_STOP_SEC_VAR_SHARED
#include "MemMap.h"

/*=====================================================================================
 * E2E Profile 5 Configuration for IPC frames
 *  The protected image is the frame in field order, little-endian, 84 bytes. The header
 *  (CRC, counter) sits behind the payload, where the frame structure has it. Each
 *  channel has its own Data ID, so that a frame in the wrong channel is rejected.
 *====================================================================================*/
#define IPC_START_SEC_CODE
#include "MemMap.h"

#define IPC_IMAGE_PAYLOAD_POS   (16U)
#define IPC_IMAGE_E2E_POS       (IPC_IMAGE_PAYLOAD_POS + IPC_FRAME_PAYLOAD_BYTES)
#define IPC_IMAGE_BYTES         (84U)
_Static_assert(IPC_IMAGE_BYTES == (IPC_IMAGE_E2E_POS + 4U), "Payload, CRC, counter and one byte of padding");
/** The frame after a lost one is accepted, its content is new and complete */
#define IPC_MAX_DELTA_COUNTER   (2U)

static const E2E_P5ConfigType IPC_E2E_Config[IPC_NUM_CHANNELS] =
{
    {   /* IPC_CHANNEL_A53_TO_M7 */
        .Offset          = (uint16)(IPC_IMAGE_E2E_POS * 8U),
        .DataLength      = (uint16)(IPC_IMAGE_BYTES * 8U),
        .DataID          = 0x0A53U,
        .MaxDeltaCounter = IPC_MAX_DELTA_COUNTER
    },
    {   /* IPC_CHANNEL_M7_TO_A53 */
        .Offset          = (uint16)(IPC_IMAGE_E2E_POS * 8U),
        .DataLength      = (uint16)(IPC_IMAGE_BYTES * 8U),
        .DataID          = 0x0B07U,
        .MaxDeltaCounter = IPC_MAX_DELTA_COUNTER
    }
};

/* A flipped bit in a counter costs one frame. The next one is in step again */
STATIC_TESTABLE E2E_P5ProtectStateType IPC_E2E_ProtectState[IPC_NUM_CHANNELS];
STATIC_TESTABLE E2E_P5CheckStateType   IPC_E2E_CheckState[IPC_NUM_CHANNELS];

static void IPC_PutU16(uint8 * const Dst, uint16 Value)
{
    Dst[0U] = (uint8)(Value & 0xFFU);
    Dst[1U] = (uint8)(Value >> 8U);
}

static void IPC_PutU32(uint8 * const Dst, uint32 Value)
{
    IPC_PutU16(&Dst[0U], (uint16)(Value & 0xFFFFU));
    IPC_PutU16(&Dst[2U], (uint16)(Value >> 16U));
}

/*=====================================================================================
 * Internal: write the frame as the byte image that Profile 5 protects
 *====================================================================================*/
static void IPC_BuildImage(
    const IPC_FrameType * const Frame,
    uint8                 Image[IPC_IMAGE_BYTES])
{
    uint32 byteIdx;

    IPC_PutU32(&Image[0U],  Frame->Magic);
    IPC_PutU32(&Image[4U],  Frame->SequenceNumber);
    IPC_PutU16(&Image[8U],  Frame->PayloadLength);
    IPC_PutU16(&Image[10U], Frame->FrameType);
    IPC_PutU32(&Image[12U], Frame->Timestamp_us);

    for (byteIdx = 0U; byteIdx < IPC_FRAME_PAYLOAD_BYTES; byteIdx++)
    {
        Image[IPC_IMAGE_PAYLOAD_POS + byteIdx] = Frame->Payload[byteIdx];
    }

    IPC_PutU16(&Image[IPC_IMAGE_E2E_POS], Frame->E2E_CRC);
    Image[IPC_IMAGE_E2E_POS + 2U] = Frame->E2E_Counter;
    Image[IPC_IMAGE_E2E_POS + 3U] = 0U;
}

/*=====================================================================================
 * Internal: check magic word, Profile 5 CRC and counter of a received frame
 *====================================================================================*/
static IPC_ReturnType IPC_CheckFrame(uint8 Channel, const IPC_FrameType * const Frame)
{
    IPC_ReturnType       retVal    = IPC_E_CRC;
    E2E_PCheckStatusType e2eStatus = E2E_P_STATUS_ERROR;
    uint8                image[IPC_IMAGE_BYTES];

    if (Frame->Magic == IPC_MAGIC_HEADER)
    {
        IPC_BuildImage(Frame, image);

        if (E2E_P5Check(&IPC_E2E_Config[Channel], &IPC_E2E_CheckState[Channel],
                        image, (uint16)IPC_IMAGE_BYTES, &e2eStatus) == E_OK)
        {
            if ((e2eStatus == E2E_P_STATUS_OK) || (e2eStatus == E2E_P_STATUS_OKSOMELOST))
            {
                retVal = IPC_OK;
            }
            else if (e2eStatus != E2E_P_STATUS_ERROR)
            {
                retVal = IPC_E_SEQUENCE;
            }
            else
            {
                retVal = IPC_E_CRC;
            }
        }
    }

    return retVal;
}

/*=====================================================================================
 * IPC_RingBuffer_Init
 *====================================================================================*/
IPC_ReturnType IPC_RingBuffer_Init(uint8 Channel)
{
    IPC_ReturnType retVal = IPC_E_PARAM;
    uint32         byteIdx;

    if (Channel < IPC_NUM_CHANNELS)
    {
        volatile uint8 * const bytes = (volatile uint8 *)&IPC_Buffers[Channel];

        /* Indices and slots. Nothing stays of the frames from before the reset */
        for (byteIdx = 0U; byteIdx < (uint32)sizeof(IPC_RingBufferType); byteIdx++)
        {
            bytes[byteIdx] = 0U;
        }

        (void)E2E_P5ProtectInit(&IPC_E2E_ProtectState[Channel]);
        (void)E2E_P5CheckInit(&IPC_E2E_CheckState[Channel]);

        /* Clean entire buffer to shared SRAM so other core sees zeros */
        IPC_DMB();
        Os_CleanDCache((const volatile uint8 *)&IPC_Buffers[Channel], (uint32)sizeof(IPC_RingBufferType));
        IPC_DSB();

        retVal = IPC_OK;
    }

    return retVal;
}

/*=====================================================================================
 * IPC_RingBuffer_Write (Single-Producer, Lock-Free)
 *  1. Load WriteIdx
 *  2. Check not full (WriteIdx - ReadIdx < SIZE)
 *  3. Copy frame into slot[WriteIdx & MASK]
 *  4. Cache clean (this core's D-Cache → shared SRAM)
 *  5. DMB
 *  6. Store the new WriteIdx
 *====================================================================================*/
IPC_ReturnType IPC_RingBuffer_Write(
    uint8               Channel,
    const IPC_FrameType * const Frame)
{
    IPC_ReturnType retVal    = IPC_E_PARAM;
    uint32         writeIdx;
    uint32         readIdx;
    uint32         slotIdx;
    uint32         byteIdx;

    if ((Channel >= IPC_NUM_CHANNELS) || (Frame == NULL_PTR))
    {
        retVal = IPC_E_PARAM;
    }
    else
    {
        /* Snapshot indices (compiler barrier prevents hoisting) */
        IPC_COMPILER_BARRIER();
        writeIdx = IPC_Buffers[Channel].WriteIdx;
        readIdx  = IPC_Buffers[Channel].ReadIdx;
        IPC_COMPILER_BARRIER();

        if ((writeIdx - readIdx) >= IPC_RING_BUFFER_SIZE)
        {
            /* Buffer full: producer must back-pressure */
            retVal = IPC_E_FULL;
        }
        else
        {
            slotIdx = writeIdx & IPC_RING_BUFFER_SIZE_MASK;

            /* Copy frame fields into volatile slot */
            IPC_Buffers[Channel].Slots[slotIdx].Magic          = Frame->Magic;
            IPC_Buffers[Channel].Slots[slotIdx].SequenceNumber = Frame->SequenceNumber;
            IPC_Buffers[Channel].Slots[slotIdx].PayloadLength  = Frame->PayloadLength;
            IPC_Buffers[Channel].Slots[slotIdx].FrameType      = Frame->FrameType;
            IPC_Buffers[Channel].Slots[slotIdx].Timestamp_us   = Frame->Timestamp_us;
            IPC_Buffers[Channel].Slots[slotIdx].E2E_CRC        = Frame->E2E_CRC;
            IPC_Buffers[Channel].Slots[slotIdx].E2E_Counter    = Frame->E2E_Counter;

            for (byteIdx = 0U; byteIdx < IPC_FRAME_PAYLOAD_BYTES; byteIdx++)
            {
                IPC_Buffers[Channel].Slots[slotIdx].Payload[byteIdx] =
                    Frame->Payload[byteIdx];
            }

            /* Clean D-Cache: push this slot to shared SRAM */
            Os_CleanDCache((const volatile uint8 *)&IPC_Buffers[Channel].Slots[slotIdx], (uint32)sizeof(IPC_FrameType));

            /* The consumer sees the frame before the new index */
            IPC_DMB();
            IPC_Buffers[Channel].WriteIdx = writeIdx + 1U;
            IPC_DSB();

            retVal = IPC_OK;
        }
    }

    return retVal;
}

/*=====================================================================================
 * IPC_RingBuffer_Read (Single-Consumer, Lock-Free)
 *  1. Load ReadIdx
 *  2. Check not empty (WriteIdx != ReadIdx), and no more frames than slots
 *  3. Invalidate D-Cache for slot (force reload from shared SRAM)
 *  4. Copy slot data to local frame
 *  5. Verify Magic and E2E Profile 5
 *  6. Mark the slot as read, cache clean, DMB
 *  7. Store the new ReadIdx, also for a frame that failed the check
 *====================================================================================*/
IPC_ReturnType IPC_RingBuffer_Read(
    uint8          Channel,
    IPC_FrameType * const Frame)
{
    IPC_ReturnType       retVal   = IPC_E_PARAM;
    uint32               readIdx;
    uint32               writeIdx;
    uint32               slotIdx;
    uint32               byteIdx;

    if ((Channel >= IPC_NUM_CHANNELS) || (Frame == NULL_PTR))
    {
        retVal = IPC_E_PARAM;
    }
    else
    {
        IPC_COMPILER_BARRIER();
        writeIdx = IPC_Buffers[Channel].WriteIdx;
        readIdx  = IPC_Buffers[Channel].ReadIdx;
        IPC_COMPILER_BARRIER();

        if (writeIdx == readIdx)
        {
            retVal = IPC_E_EMPTY;
        }
        else if ((writeIdx - readIdx) > IPC_RING_BUFFER_SIZE)
        {
            /* A bit of an index has flipped. The frames in the ring are given up; the next one
             * is in step again */
            IPC_Buffers[Channel].ReadIdx = writeIdx;
            IPC_DSB();
            retVal = IPC_E_INDEX;
        }
        else
        {
            slotIdx = readIdx & IPC_RING_BUFFER_SIZE_MASK;

            /* Invalidate D-Cache: force reload from shared SRAM */
            Os_InvalidateDCache((const volatile uint8 *)&IPC_Buffers[Channel].Slots[slotIdx], (uint32)sizeof(IPC_FrameType));
            IPC_DMB();

            /* Copy volatile slot → local frame */
            Frame->Magic          = IPC_Buffers[Channel].Slots[slotIdx].Magic;
            Frame->SequenceNumber = IPC_Buffers[Channel].Slots[slotIdx].SequenceNumber;
            Frame->PayloadLength  = IPC_Buffers[Channel].Slots[slotIdx].PayloadLength;
            Frame->FrameType      = IPC_Buffers[Channel].Slots[slotIdx].FrameType;
            Frame->Timestamp_us   = IPC_Buffers[Channel].Slots[slotIdx].Timestamp_us;
            Frame->E2E_CRC        = IPC_Buffers[Channel].Slots[slotIdx].E2E_CRC;
            Frame->E2E_Counter    = IPC_Buffers[Channel].Slots[slotIdx].E2E_Counter;

            for (byteIdx = 0U; byteIdx < IPC_FRAME_PAYLOAD_BYTES; byteIdx++)
            {
                Frame->Payload[byteIdx] =
                    IPC_Buffers[Channel].Slots[slotIdx].Payload[byteIdx];
            }

            retVal = IPC_CheckFrame(Channel, Frame);

            /* Marked as read. The mark is in the shared memory and the copy is complete before
             * the producer can use the slot again. A rejected frame is consumed as well: the
             * producer never rewrites a used slot, so leaving it in place would block the
             * channel for good after a single corrupted frame. */
            IPC_Buffers[Channel].Slots[slotIdx].Magic = 0U;
            Os_CleanDCache((const volatile uint8 *)&IPC_Buffers[Channel].Slots[slotIdx], (uint32)sizeof(IPC_FrameType));
            IPC_DMB();
            IPC_Buffers[Channel].ReadIdx = readIdx + 1U;
            IPC_DSB();
        }
    }

    return retVal;
}

/*=====================================================================================
 * IPC_RingBuffer_GetCount
 *====================================================================================*/
uint32 IPC_RingBuffer_GetCount(uint8 Channel)
{
    uint32 count = 0U;

    if (Channel < IPC_NUM_CHANNELS)
    {
        IPC_COMPILER_BARRIER();
        count = IPC_Buffers[Channel].WriteIdx - IPC_Buffers[Channel].ReadIdx;
        IPC_COMPILER_BARRIER();

        if (count > IPC_RING_BUFFER_SIZE)
        {
            /* A bit of an index has flipped. The ring counts as full, as in the function for
             * writing, until the next read gives it up */
            count = IPC_RING_BUFFER_SIZE;
        }
    }

    return count;
}

/*=====================================================================================
 * IPC_RingBuffer_ProtectFrame: producer-side E2E Profile 5 protection
 *====================================================================================*/
IPC_ReturnType IPC_RingBuffer_ProtectFrame(
    uint8                 Channel,
    IPC_FrameType * const Frame)
{
    IPC_ReturnType retVal = IPC_E_PARAM;
    uint8          image[IPC_IMAGE_BYTES];

    if ((Channel < IPC_NUM_CHANNELS) && (Frame != NULL_PTR))
    {
        IPC_BuildImage(Frame, image);

        if (E2E_P5Protect(&IPC_E2E_Config[Channel], &IPC_E2E_ProtectState[Channel],
                          image, (uint16)IPC_IMAGE_BYTES) == E_OK)
        {
            Frame->E2E_CRC     = (uint16)((uint16)image[IPC_IMAGE_E2E_POS] |
                                          (uint16)((uint16)image[IPC_IMAGE_E2E_POS + 1U] << 8U));
            Frame->E2E_Counter = image[IPC_IMAGE_E2E_POS + 2U];
            retVal             = IPC_OK;
        }
    }

    return retVal;
}

#define IPC_STOP_SEC_CODE
#include "MemMap.h"
