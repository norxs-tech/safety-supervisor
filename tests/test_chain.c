/**
 * =====================================================================================
 * @file        test_chain.c
 * @brief       Tests of the whole device: a command on its way from the network over the
 *              firewall, the shared memory and the safety chain to the actuators. Loss of
 *              commands at every point in time, stop of the vehicle, and a flipped bit in the
 *              packet, in the shared memory, and before every access to the variables of the
 *              safety chain. No wrong command may reach the actuators.
 * @project     Autonomous Safety-Supervisor Gateway (SEooC)
 * @standards   ISO 26262-6 (software integration and verification), UN R155
 * @author      norxs-lab
 * @copyright   (c) 2026 norxs Technology LLC. All rights reserved.
 *              Contact: contact@norxs.com | https://www.norxs.com/
 * @license     SPDX-License-Identifier: LicenseRef-norxs-RI-1.0
 * =====================================================================================
 */

#include <math.h>
#include "test_support.h"
#include "E2E.h"
#include "IPC_RingBuffer.h"
#include "app_idps.h"
#include "sim_core.h"
#include "sim_network.h"
#include "sim_swt.h"
#include "sim_vehicle.h"

/* Private in the product (IPC_RingBuffer.c) */
extern volatile IPC_RingBufferType IPC_Buffers[IPC_NUM_CHANNELS];
extern E2E_P5ProtectStateType      IPC_E2E_ProtectState[IPC_NUM_CHANNELS];
extern E2E_P5CheckStateType        IPC_E2E_CheckState[IPC_NUM_CHANNELS];

#define CHANNEL         IPC_CHANNEL_A53_TO_M7
#define SOURCE          (0x0A000002U)                                   /* Perception computer */
#define COMMAND_BYTES   ((uint32)sizeof(AiCommandType))
#define PACKET_BYTES    (SIM_NETWORK_HEADER_BYTES + COMMAND_BYTES + SIM_NETWORK_MAC_BYTES)

/*=====================================================================================
 * Way of a command
 *====================================================================================*/
static uint32 last_number;      /* Of the last command that was made. Each one has its own values */

static float32 steer_of(uint32 Number) { return 0.5f + (0.001f * (float32)(Number % 1000U)); }
static float32 accel_of(uint32 Number) { return 2.0f - (0.001f * (float32)(Number % 1000U)); }

static AiCommandType command_of(uint32 Number)
{
    const AiCommandType command = {
        .RequestedSteerAngle_deg = steer_of(Number), .RequestedAcceleration_mps2 = accel_of(Number), .AutonomyLevel = 4U };

    return command;
}

/* Packet of the perception computer with the next command */
static void make_next_packet(uint8 Packet[PACKET_BYTES])
{
    AiCommandType command;

    last_number++;
    command = command_of(last_number);
    (void)SimNetwork_MakeCommand(Packet, (const uint8 *)&command, COMMAND_BYTES);
}

static void write_frame(IPC_FrameTypeId Type, const uint8 *Payload, uint32 Bytes)
{
    IPC_FrameType frame = { .Magic = IPC_MAGIC_HEADER, .FrameType = Type, .PayloadLength = (uint16)Bytes };
    uint32        i;

    for (i = 0U; i < Bytes; i++) { frame.Payload[i] = Payload[i]; }
    (void)IPC_RingBuffer_ProtectFrame(CHANNEL, &frame);
    (void)IPC_RingBuffer_Write(CHANNEL, &frame);
}

/* Network process of the integrator: a packet with a command that the firewall lets pass is
 * written to the shared memory */
static void receive_packet(const uint8 Packet[PACKET_BYTES])
{
    const uint32 service = ((uint32)Packet[0] << 8U) | Packet[1];

    if (IDPS_ProcessPacket(SOURCE, Packet, PACKET_BYTES) && (service == SIM_NETWORK_COMMANDS))
    {
        write_frame(IPC_FRAME_AI_STEER_CMD, &Packet[SIM_NETWORK_HEADER_BYTES], COMMAND_BYTES);
    }
}

static void send_next(void)
{
    uint8 packet[PACKET_BYTES];

    make_next_packet(packet);
    receive_packet(packet);
}

/* The vehicle drives with commands from the network */
static void start_network(float32 Speed_mps)
{
    (void)start_device(Speed_mps);
    IDPS_Init();
    last_number        = 0U;
    SimVehicle.Release = TRUE;
    send_next();
    run_cycle();
}

/* TRUE if the last command to the actuators is the one with this number, without a change */
static boolean is_command(uint32 Number)
{
    const ChassisCommandType * const command = &SimVehicle.Command;

    return ((command->SafeStateActive == FALSE) && (command->SafetyEnvelopeStatus == 0U) &&
            (is_same(command->CommandedSteerAngle_deg, steer_of(Number)) == TRUE) &&
            (is_same(command->CommandedAcceleration_mps2, accel_of(Number)) == TRUE)) ? TRUE : FALSE;
}

/* TRUE if it belongs to a stop that has begun at the angle of the command Number or before */
static boolean is_stop(uint32 Number)
{
    const ChassisCommandType * const command = &SimVehicle.Command;

    return ((command->SafeStateActive == TRUE) && (command->SafetyEnvelopeStatus == 2U) &&
            (command->CommandedSteerAngle_deg >= 0.0f) && (command->CommandedSteerAngle_deg <= steer_of(Number)) &&
            (command->CommandedAcceleration_mps2 <= -2.0f) &&
            (command->CommandedAcceleration_mps2 >= -3.5f)) ? TRUE : FALSE;
}

/*=====================================================================================
 * Time
 *====================================================================================*/

/* The last command comes Phase_ms after a run of the safety chain, the next one Gap_ms later, and
 * from then on one every 10 ms. Returns the time from the last command to the first command of the
 * stop, or 0 if there is none */
static uint32 time_to_stop(uint32 Phase_ms, uint32 Gap_ms)
{
    uint32 time = 0U;
    uint32 i;

    start_network(20.0f);
    for (i = 0U; i < Phase_ms; i++) { run_millisecond(); }
    send_next();
    for (i = 1U; i <= (Gap_ms + 40U); i++)
    {
        run_millisecond();
        if ((time == 0U) && (SimVehicle.Command.SafeStateActive == TRUE)) { time = i; }
        if ((i >= Gap_ms) && (((i - Gap_ms) % 10U) == 0U))                { send_next(); }
    }
    return time;
}

static int test_time(void)
{
    uint32 phase;
    uint32 i;

    for (phase = 0U; phase < 10U; phase++)
    {
        /* 1. A command that comes at any point in time reaches the actuators in the next cycle */
        start_network(20.0f);
        CHECK(is_command(last_number) == TRUE, "First command");
        for (i = 0U; i < 1000U; i++)
        {
            if ((i % 10U) == phase) { send_next(); }
            run_millisecond();
            CHECK(((i % 10U) != 9U) || (is_command(last_number) == TRUE), "Command not passed on in the next cycle");
        }
        CHECK(SimVehicle.Commands == 101U, "Number of commands to the actuators");

        /* 2. Without a further command the stop begins 21 to 30 ms after the last one, always
         *    with the third cycle. A gap that ends before is tolerated */
        for (i = 1U; i <= 50U; i++)
        {
            CHECK(time_to_stop(phase, i) == ((i > (29U - phase)) ? (30U - phase) : 0U), "Time to the stop");
        }
    }
    return PASS;
}

/*=====================================================================================
 * Stop of the vehicle
 *====================================================================================*/
static int test_full_stop(void)
{
    float32 start_deg;
    float32 start_mps;
    float32 expected_s;
    uint32  cycle = 0U;
    uint32  i;

    /* 3. No command any more at 30 m/s. The sensors follow the actuators. Every command of the
     *    stop agrees with the formulas, and at standstill the brake is held */
    start_network(30.0f);
    SimVehicle.Model = TRUE;
    for (i = 0U; i < 20U; i++) { send_next(); run_cycle(); }
    CHECK(is_command(last_number) == TRUE, "Driving with the model of the vehicle");
    start_deg = steer_of(last_number);
    run_cycle();
    CHECK(is_command(last_number) == TRUE, "Command after one cycle without a new one");
    start_mps = SimVehicle.Speed_mps;
    for (run_cycle(); brake_is_held() == FALSE; run_cycle())
    {
        CHECK(stop_command_is(start_deg, cycle) == TRUE, "Command of the stop");
        cycle++;
        CHECK(cycle < 1000U, "No standstill after 10 s");
    }
    /* The first half second takes 1.375 m/s, then the deceleration is 3.5 m/s². The brake is held
     * below 0.5 m/s */
    expected_s = 0.5f + ((start_mps - 1.375f - 0.5f) / 3.5f);
    CHECK(fabsf(((float32)cycle * 0.01f) - expected_s) < 0.05f, "Time to standstill");
    for (i = 0U; i < 100U; i++)
    {
        run_cycle();
        CHECK(brake_is_held() == TRUE, "Brake released");
    }
    CHECK(SimVehicle.Speed_mps == 0.0f, "Vehicle moves");
    CHECK(SimSwt.Resets == 0U, "Reset during the stop");
    return PASS;
}

/*=====================================================================================
 * Frames
 *====================================================================================*/
static int test_frames(void)
{
    AiCommandType command;
    uint32        i;
    uint32        k;

    /* 4. Commands for steering and for acceleration have the same payload. A frame of another type
     *    or one that is too short is no command */
    start_network(20.0f);
    clear_event(DEM_EVENT_IPC_E2E_ERROR);
    clear_event(DEM_EVENT_IPC_BUFFER_OVERFLOW);
    command = command_of(2U);
    write_frame(IPC_FRAME_AI_ACCEL_CMD, (const uint8 *)&command, COMMAND_BYTES);
    run_cycle();
    CHECK(is_command(2U) == TRUE, "Command for the acceleration");
    command = command_of(3U);
    write_frame(IPC_FRAME_DIAG_EVENT, (const uint8 *)&command, COMMAND_BYTES);
    write_frame(IPC_FRAME_AI_STEER_CMD, (const uint8 *)&command, COMMAND_BYTES - 1U);
    write_frame(IPC_FRAME_AI_ACCEL_CMD, (const uint8 *)&command, COMMAND_BYTES - 1U);
    run_cycle();
    CHECK(is_command(2U) == TRUE, "Frame that is no command");

    /* 5. The last one of several commands counts. A ring that is full in two cycles in a row is
     *    recorded, until it has not been full in three */
    for (i = 1U; i <= 2U; i++)
    {
        CHECK(event_failed(DEM_EVENT_IPC_BUFFER_OVERFLOW) == FALSE, "Full ring recorded in the first cycle");
        for (k = 1U; k <= IPC_RING_BUFFER_SIZE; k++)
        {
            command = command_of(k);
            write_frame(IPC_FRAME_AI_STEER_CMD, (const uint8 *)&command, COMMAND_BYTES);
        }
        run_cycle();
        CHECK(is_command(IPC_RING_BUFFER_SIZE) == TRUE, "Last command of a full ring");
    }
    for (i = 1U; i <= 3U; i++)
    {
        CHECK(event_failed(DEM_EVENT_IPC_BUFFER_OVERFLOW) == TRUE, "Full ring not recorded");
        for (k = 1U; k < IPC_RING_BUFFER_SIZE; k++)
        {
            command = command_of(k);
            write_frame(IPC_FRAME_AI_STEER_CMD, (const uint8 *)&command, COMMAND_BYTES);
        }
        run_cycle();
    }
    CHECK(event_failed(DEM_EVENT_IPC_BUFFER_OVERFLOW) == FALSE, "Event not ended");
    CHECK(event_failed(DEM_EVENT_IPC_E2E_ERROR) == FALSE, "Valid frame recorded as an error");

    /* 6. Two frames in a row that fail the check are recorded. The next one is out of step, and
     *    three good ones end the event */
    for (i = 0U; i < 6U; i++)
    {
        CHECK(event_failed(DEM_EVENT_IPC_E2E_ERROR) == ((i >= 2U) ? TRUE : FALSE), "Event of the check of the frames");
        command = command_of(i);
        write_frame(IPC_FRAME_AI_STEER_CMD, (const uint8 *)&command, COMMAND_BYTES);
        if (i < 2U) { IPC_Buffers[CHANNEL].Slots[(IPC_Buffers[CHANNEL].WriteIdx - 1U) % IPC_RING_BUFFER_SIZE].Payload[0] ^= 1U; }
        run_cycle();
    }
    CHECK(event_failed(DEM_EVENT_IPC_E2E_ERROR) == FALSE, "Event not ended");

    /* 6b. Indices with an impossible distance count as one frame that fails the check */
    IPC_Buffers[CHANNEL].WriteIdx ^= 0x80000000UL;
    run_cycle();
    CHECK(event_failed(DEM_EVENT_IPC_E2E_ERROR) == FALSE, "Flipped bit in an index recorded as several errors");
    return PASS;
}

/*=====================================================================================
 * Flipped bits before the safety chain
 *====================================================================================*/

/* Bytes of the header that the firewall does not check: method, client, session, version of the
 * interface, type and return code. They do not change the command */
static boolean is_without_effect(uint32 Byte)
{
    return ((Byte == 2U) || (Byte == 3U) || ((Byte >= 8U) && (Byte <= 11U)) ||
            ((Byte >= 13U) && (Byte <= 15U))) ? TRUE : FALSE;
}

static int test_packet_bits(void)
{
    uint8  packet[PACKET_BYTES];
    uint32 bit;

    /* 7. Every bit of the packet. The command reaches the actuators unchanged or not at all */
    start_network(20.0f);
    for (bit = 0U; bit < (8U * PACKET_BYTES); bit++)
    {
        make_next_packet(packet);
        packet[bit / 8U] ^= (uint8)(1U << (bit % 8U));
        receive_packet(packet);
        run_cycle();
        CHECK(is_command((is_without_effect(bit / 8U) == TRUE) ? last_number : (last_number - 1U)) == TRUE,
              "Changed packet");
        send_next();
        run_cycle();
        CHECK(is_command(last_number) == TRUE, "Command after a changed packet");
    }
    return PASS;
}

/* Bits of the shared memory and of the counters that take part in the way of one frame */
#define INDEX_BITS      (64U)
#define SLOT_BITS       (8U * (uint32)sizeof(IPC_FrameType))
#define COUNTER_BITS    (16U)

static void flip_shared_bit(uint32 Slot, uint32 Bit)
{
    volatile uint8 * const slot = (volatile uint8 *)&IPC_Buffers[CHANNEL].Slots[Slot];

    if (Bit < 32U)                                { IPC_Buffers[CHANNEL].WriteIdx ^= (1UL << Bit); }
    else if (Bit < INDEX_BITS)                    { IPC_Buffers[CHANNEL].ReadIdx ^= (1UL << (Bit - 32U)); }
    else if (Bit < (INDEX_BITS + 8U))             { IPC_E2E_ProtectState[CHANNEL].Counter ^= (uint8)(1U << (Bit - INDEX_BITS)); }
    else if (Bit < (INDEX_BITS + COUNTER_BITS))   { IPC_E2E_CheckState[CHANNEL].Counter ^= (uint8)(1U << (Bit - INDEX_BITS - 8U)); }
    else                                          { slot[(Bit - INDEX_BITS - COUNTER_BITS) / 8U] ^= (uint8)(1U << (Bit % 8U)); }
}

static int test_shared_bits(void)
{
    uint32 bit;
    uint32 moment;
    uint32 cycle;

    /* 8. Every bit of both indices, of the counters on both sides and of the slot in use, before
     *    and after the frame is written. It costs one frame at most: the command of the cycle
     *    before is used once more, and the vehicle does not stop */
    start_network(20.0f);
    for (bit = 0U; bit < (INDEX_BITS + COUNTER_BITS + SLOT_BITS); bit++)
    {
        for (moment = 0U; moment < 2U; moment++)
        {
            const uint32 slot = IPC_Buffers[CHANNEL].WriteIdx % IPC_RING_BUFFER_SIZE;
            uint32       lost = 0U;

            for (cycle = 0U; cycle < 3U; cycle++)
            {
                if ((cycle == 0U) && (moment == 0U)) { flip_shared_bit(slot, bit); }
                send_next();
                if ((cycle == 0U) && (moment == 1U)) { flip_shared_bit(slot, bit); }
                run_cycle();
                if (is_command(last_number) == FALSE)
                {
                    lost++;
                    CHECK(is_command(last_number - 1U) == TRUE, "Wrong command after a flipped bit in the shared memory");
                }
            }
            CHECK(lost <= 1U, "More than one frame lost by a flipped bit");
            CHECK(is_command(last_number) == TRUE, "Channel not in step again");
        }
    }
    return PASS;
}

/*=====================================================================================
 * Flipped bits in the safety chain
 *====================================================================================*/

/* One cycle with a new command. FALSE if a command to the actuators is neither this one nor one of
 * the stop, or if no cycle has come */
static boolean cycle_is_right(void)
{
    const uint32 cycles   = SimVehicle.Cycles;
    uint32       commands = SimVehicle.Commands;
    boolean      right    = TRUE;
    uint32       i;

    send_next();
    for (i = 0U; i < 10U; i++)
    {
        run_millisecond();
        if ((SimVehicle.Commands != commands) && (is_command(last_number) == FALSE) && (is_stop(last_number) == FALSE))
        {
            right = FALSE;
        }
        commands = SimVehicle.Commands;
    }
    return ((right == TRUE) && (SimVehicle.Cycles != cycles)) ? TRUE : FALSE;
}

static int test_every_access(void)
{
    uint32  runs  = 0U;
    uint32  stops = 0U;
    uint32  step;
    boolean last  = FALSE;

    /* 9. All variables that are stored twice: one bit flips before one access to one of them, in a
     *    cycle in which all tasks run. Every access has its turn, with a bit of the value and
     *    with one of its inverse */
    for (step = 1U; last == FALSE; step++)
    {
        uint32 copy;

        for (copy = 0U; copy < 2U; copy++)
        {
            boolean stopped;

            start_network(20.0f);
            Os_Release[2]         = 20U;    /* Diagnostics in the next cycle */
            Os_Release_Inverse[2] = ~20U;
            clear_event(DEM_EVENT_DATA_CORRUPTED);
            SimCore.Steps   = 0U;
            SimCore.FlipAt  = step;
            SimCore.FlipBit = (8U * copy) + (step % 8U);

            CHECK(cycle_is_right() == TRUE, "Wrong command in the cycle of a flipped bit");
            last           = (SimCore.Steps < step) ? TRUE : FALSE;
            stopped        = SimVehicle.Command.SafeStateActive;
            SimCore.FlipAt = 0U;
            CHECK(cycle_is_right() == TRUE, "Wrong command in the cycle after a flipped bit");
            CHECK((SimVehicle.Cycles - SimVehicle.Commands) <= 1U, "More than one command lost by a flipped bit");
            CHECK((stopped == FALSE) || (is_stop(last_number) == TRUE), "Stop ended without a release");
            CHECK((event_failed(DEM_EVENT_DATA_CORRUPTED) == FALSE) || (is_stop(last_number) == TRUE),
                  "Flipped bit noticed, but no stop");
            runs++;
            if (is_stop(last_number) == TRUE) { stops++; }
        }
    }
    CHECK((last == TRUE) && (is_command(last_number) == TRUE), "Stop without a flipped bit");
    printf("      %u flipped bits before an access, %u of them stop the vehicle\n", (unsigned)runs, (unsigned)stops);
    clear_event(DEM_EVENT_DATA_CORRUPTED);
    return PASS;
}

int test_chain(void)
{
    if (test_time() != PASS)         { return FAIL; }
    if (test_full_stop() != PASS)    { return FAIL; }
    if (test_frames() != PASS)       { return FAIL; }
    if (test_packet_bits() != PASS)  { return FAIL; }
    if (test_shared_bits() != PASS)  { return FAIL; }
    if (test_every_access() != PASS) { return FAIL; }

    printf("PASS: Safety chain (network to actuators, loss of commands, full stop, flipped bits)\n");
    return PASS;
}
