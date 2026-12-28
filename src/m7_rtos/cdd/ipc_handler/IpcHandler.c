/**
 * =====================================================================================
 * @file        IpcHandler.c
 * @brief       Receiver of the commands of the perception computer. Reads the ring buffer
 *              A53 → M7 in every cycle and writes the last valid command to the port
 *              AiCommand. The ring buffer driver has checked CRC and sequence before.
 *
 *              A full ring buffer at the start of a cycle means that the sender had no place
 *              for a further frame. The event DEM_EVENT_IPC_BUFFER_OVERFLOW records it.
 *
 *              The component needs no variables. A command that does not come is found by
 *              the safety arbitrator, which knows the age of the last one.
 * @project     Autonomous Safety-Supervisor Gateway (SEooC)
 * @standards   ISO 26262-6 ASIL D, AUTOSAR R25-11
 * @author      norxs-lab
 * @copyright   (c) 2026 norxs Technology LLC. All rights reserved.
 *              Contact: contact@norxs.com | https://www.norxs.com/
 * @license     SPDX-License-Identifier: LicenseRef-norxs-RI-1.0
 * =====================================================================================
 */

#include "Rte_IpcHandler.h"
#include "Dem.h"
#include "IPC_RingBuffer.h"
#include "WdgM.h"

/*=====================================================================================
 * Internal: Pass on the command of a valid frame. Other frames are not for this component
 *====================================================================================*/
static void IpcHandler_ForwardCommand(const IPC_FrameType * const Frame)
{
    AiCommandType command;
    uint8 * const bytes = (uint8 *)&command;
    uint32        i;

    if (((Frame->FrameType == IPC_FRAME_AI_STEER_CMD) || (Frame->FrameType == IPC_FRAME_AI_ACCEL_CMD)) &&
        (Frame->PayloadLength >= (uint16)sizeof(command)))
    {
        for (i = 0U; i < (uint32)sizeof(command); i++)
        {
            bytes[i] = Frame->Payload[i];
        }
        (void)Rte_Write_AiCommand_Data(&command);
    }
}

/*=====================================================================================
 * IpcHandler_Run10ms
 *  The frames that wait at the beginning are read, one ring buffer at most. A frame that comes
 *  in the meantime is read in the next cycle, so a fast sender cannot prolong this one.
 *====================================================================================*/
void IpcHandler_Run10ms(void)
{
    IPC_FrameType       frame;
    IPC_ReturnType      result;
    Dem_EventStatusType overflow = DEM_EVENT_STATUS_PREPASSED;
    uint32              frames;

    (void)WdgM_CheckpointReached(WDGM_SE_IPC_HANDLER, WDGM_CP_IPC_RX);

    frames = IPC_RingBuffer_GetCount(IPC_CHANNEL_A53_TO_M7);
    if (frames >= IPC_RING_BUFFER_SIZE)
    {
        overflow = DEM_EVENT_STATUS_PREFAILED;
    }
    (void)Dem_SetEventStatus(DEM_EVENT_IPC_BUFFER_OVERFLOW, overflow);

    for (; frames > 0U; frames--)
    {
        result = IPC_RingBuffer_Read(IPC_CHANNEL_A53_TO_M7, &frame);

        if (result == IPC_OK)
        {
            (void)Dem_SetEventStatus(DEM_EVENT_IPC_E2E_ERROR, DEM_EVENT_STATUS_PREPASSED);
            IpcHandler_ForwardCommand(&frame);
        }
        else if (result != IPC_E_EMPTY)
        {
            /* The driver has removed the frame; report it and go on with the next one */
            (void)Dem_SetEventStatus(DEM_EVENT_IPC_E2E_ERROR, DEM_EVENT_STATUS_PREFAILED);
        }
        else
        {
            /* The read before has given up the ring, because a bit of an index had flipped */
        }
    }

    (void)WdgM_CheckpointReached(WDGM_SE_IPC_HANDLER, WDGM_CP_IPC_TX);
}
