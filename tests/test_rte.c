/**
 * =====================================================================================
 * @file        test_rte.c
 * @brief       Unit tests of the variables that are stored twice (SafeData.c), of the
 *              generated access functions (Rte.c), and of the lock against interrupts (Os.c).
 *
 *              The lock is tested with an interrupt before every single byte of an access.
 *              The interrupt uses the same port from the other side. The same test with a
 *              lock that has no effect must find mixed data: it shows that the test can fail.
 * @project     Autonomous Safety-Supervisor Gateway (SEooC)
 * @standards   ISO 26262-6 (unit verification)
 * @author      norxs-lab
 * @copyright   (c) 2026 norxs Technology LLC. All rights reserved.
 *              Contact: contact@norxs.com | https://www.norxs.com/
 * @license     SPDX-License-Identifier: LicenseRef-norxs-RI-1.0
 * =====================================================================================
 */

#include <string.h>
#define RTE_CORE    /* Names of the access functions with the component */
#include "test_support.h"
#include "Os.h"
#include "Rte_IpcHandler.h"
#include "Rte_Main.h"
#include "Rte_SafeStateMgr.h"
#include "Rte_SafetyArbitrator.h"
#include "Rte_VehicleDynamics.h"
#include "Rte_VehicleIo.h"
#include "SafeData.h"
#include "sim_core.h"

/*=====================================================================================
 * safedata: variables that are stored twice
 *====================================================================================*/
#define LONGEST     (40U)
#define GUARD       (0xA5U)

static uint8 data_value[LONGEST + 1U];
static uint8 data_inverse[LONGEST + 1U];
static uint8 data_target[LONGEST + 1U];

static void fill(uint8 *Memory, uint8 Value)
{
    (void)memset(Memory, Value, LONGEST + 1U);
}

/* The load is refused, gives zeros, and writes nothing behind the variable */
static boolean load_refused(uint32 Bytes)
{
    boolean result;
    uint32  i;

    fill(data_target, GUARD);
    result = (SafeData_Load(data_target, data_value, data_inverse, Bytes) == FALSE) ? TRUE : FALSE;
    for (i = 0U; i <= LONGEST; i++)
    {
        if (data_target[i] != ((i < Bytes) ? 0U : GUARD)) { result = FALSE; }
    }
    return result;
}

int test_safe_data(void)
{
    uint8  source[LONGEST];
    uint32 bytes;
    uint32 i;

    for (bytes = 0U; bytes <= LONGEST; bytes++)
    {
        /* 1. Both copies are complete, one is the inverse of the other, and the load gives the
         *    value back. Nothing is written behind the end */
        for (i = 0U; i < LONGEST; i++) { source[i] = (uint8)((i * 37U) + bytes); }
        fill(data_value, GUARD);
        fill(data_inverse, GUARD);
        fill(data_target, GUARD);
        SafeData_Store(data_value, data_inverse, source, bytes);
        CHECK(SafeData_Load(data_target, data_value, data_inverse, bytes) == TRUE, "Stored variable refused");
        for (i = 0U; i <= LONGEST; i++)
        {
            CHECK(data_value[i] == ((i < bytes) ? source[i] : GUARD), "First copy");
            CHECK(data_inverse[i] == ((i < bytes) ? (uint8)(255U - source[i]) : GUARD), "Second copy");
            CHECK(data_target[i] == ((i < bytes) ? source[i] : GUARD), "Loaded value");
        }

        /* 2. Every flipped bit in one of the two copies */
        for (i = 0U; i < (8U * bytes); i++)
        {
            data_value[i / 8U] ^= (uint8)(1U << (i % 8U));
            CHECK(load_refused(bytes) == TRUE, "Flipped bit in the first copy accepted");
            data_value[i / 8U] ^= (uint8)(1U << (i % 8U));
            data_inverse[i / 8U] ^= (uint8)(1U << (i % 8U));
            CHECK(load_refused(bytes) == TRUE, "Flipped bit in the second copy accepted");
            data_inverse[i / 8U] ^= (uint8)(1U << (i % 8U));
        }
        CHECK(SafeData_Load(data_target, data_value, data_inverse, bytes) == TRUE, "Healed variable refused");
    }

    /* 3. Memory that has never been stored: zeros after the start, or ones */
    for (i = 0U; i < 2U; i++)
    {
        fill(data_value, (i == 0U) ? 0x00U : 0xFFU);
        fill(data_inverse, (i == 0U) ? 0x00U : 0xFFU);
        for (bytes = 1U; bytes <= LONGEST; bytes++)
        {
            CHECK(load_refused(bytes) == TRUE, "Variable that was never stored accepted");
        }
    }

    printf("PASS: Variables stored twice (all sizes, every flipped bit, never stored)\n");
    return PASS;
}

/*=====================================================================================
 * Ports of the RTE. Every one has a sender and one or two receivers
 *====================================================================================*/
typedef union
{
    uint8                 Bytes[sizeof(RawSensorsType)];
    RawSensorsType        RawSensors;
    float32               RoadFriction;
    boolean               ReleaseRequest;
    AiCommandType         AiCommand;
    VehicleStateType      VehicleState;
    ArbitrationResultType ArbitrationResult;
    ChassisCommandType    ChassisCommand;
    SafeStateStatusType   SafeStateStatus;
} PortDataType;

typedef struct
{
    uint32 Bytes;
    void (*Write)(const PortDataType *Data);
    struct
    {
        Std_ReturnType (*Read)(PortDataType *Data);
        boolean (*IsUpdated)(void);         /* NULL: receiver without an update flag */
    } Receiver[2];
} PortType;

#define WRITE(sender, port) \
    static void write_##port(const PortDataType *Data) { (void)Rte_Write_##sender##_##port##_Data(&Data->port); }
#define WRITE_VALUE(sender, port) \
    static void write_##port(const PortDataType *Data) { (void)Rte_Write_##sender##_##port##_Data(Data->port); }
#define READ(receiver, port) \
    static Std_ReturnType receiver##_##port(PortDataType *Data) { return Rte_Read_##receiver##_##port##_Data(&Data->port); }
#define FLAG(receiver, port)    Rte_IsUpdated_##receiver##_##port##_Data
#define BYTES(port)             ((uint32)sizeof(((PortDataType *)0)->port))

WRITE(VehicleIo, RawSensors)
WRITE_VALUE(VehicleIo, RoadFriction)
WRITE_VALUE(VehicleIo, ReleaseRequest)
WRITE(IpcHandler, AiCommand)
WRITE(VehicleDynamics, VehicleState)
WRITE(SafetyArbitrator, ArbitrationResult)
WRITE(SafeStateMgr, ChassisCommand)
WRITE(SafeStateMgr, SafeStateStatus)
READ(VehicleDynamics, RawSensors)
READ(VehicleDynamics, RoadFriction)
READ(SafetyArbitrator, ReleaseRequest)
READ(SafetyArbitrator, AiCommand)
READ(SafetyArbitrator, VehicleState)
READ(SafeStateMgr, VehicleState)
READ(SafeStateMgr, ArbitrationResult)
READ(VehicleIo, ChassisCommand)
READ(SafetyArbitrator, SafeStateStatus)

#define PORTS   (8U)

static const PortType ports[PORTS] = {
    { BYTES(RawSensors), write_RawSensors, { { VehicleDynamics_RawSensors, FLAG(VehicleDynamics, RawSensors) } } },
    { BYTES(RoadFriction), write_RoadFriction, { { VehicleDynamics_RoadFriction, FLAG(VehicleDynamics, RoadFriction) } } },
    { BYTES(ReleaseRequest), write_ReleaseRequest,
      { { SafetyArbitrator_ReleaseRequest, FLAG(SafetyArbitrator, ReleaseRequest) } } },
    { BYTES(AiCommand), write_AiCommand, { { SafetyArbitrator_AiCommand, FLAG(SafetyArbitrator, AiCommand) } } },
    { BYTES(VehicleState), write_VehicleState,
      { { SafetyArbitrator_VehicleState, FLAG(SafetyArbitrator, VehicleState) }, { SafeStateMgr_VehicleState, NULL } } },
    { BYTES(ArbitrationResult), write_ArbitrationResult,
      { { SafeStateMgr_ArbitrationResult, FLAG(SafeStateMgr, ArbitrationResult) } } },
    { BYTES(ChassisCommand), write_ChassisCommand, { { VehicleIo_ChassisCommand, FLAG(VehicleIo, ChassisCommand) } } },
    { BYTES(SafeStateStatus), write_SafeStateStatus, { { SafetyArbitrator_SafeStateStatus, NULL } } } };

/* Two sets of data without a common byte. No value of them is a NaN */
static PortDataType pattern[2];

static void make_patterns(void)
{
    uint32 i;

    for (i = 0U; i < sizeof(PortDataType); i++)
    {
        pattern[0].Bytes[i] = (uint8)(0x01U + i);
        pattern[1].Bytes[i] = (uint8)(0x31U + i);
    }
}

/* Number of the pattern that a receiver gets. 2: zeros and RTE_E_INVALID, 3: anything else */
static uint32 read_pattern(const PortType *Port, uint32 Receiver)
{
    static const PortDataType zeros = { .Bytes = { 0U } };
    PortDataType         data;
    const Std_ReturnType result = Port->Receiver[Receiver].Read(&data);
    uint32               number = 3U;

    if ((result == RTE_E_OK) && (memcmp(&data, &pattern[0], Port->Bytes) == 0))      { number = 0U; }
    else if ((result == RTE_E_OK) && (memcmp(&data, &pattern[1], Port->Bytes) == 0)) { number = 1U; }
    else if ((result == RTE_E_INVALID) && (memcmp(&data, &zeros, Port->Bytes) == 0)) { number = 2U; }
    else                                                                             { /* Mixed data */ }
    return number;
}

/* TRUE if the port has no receiver with an update flag, or if the flag has this value. Only the
 * first receiver of a port can have one */
static boolean flag_is(const PortType *Port, boolean Expected)
{
    return ((Port->Receiver[0].IsUpdated == NULL) || (Port->Receiver[0].IsUpdated() == Expected)) ? TRUE : FALSE;
}

static int test_initial_values(void)
{
    static const PortDataType expected[PORTS] = {
        [5] = { .ArbitrationResult = { .SafeStateActive = TRUE, .SafetyEnvelopeStatus = 2U } },
        [6] = { .ChassisCommand = { .CommandedAcceleration_mps2 = -2.0f, .SafeStateActive = TRUE,
                                    .SafetyEnvelopeStatus = 2U } },
        [7] = { .SafeStateStatus = { .Active = TRUE } } };
    PortDataType data;
    uint32       i;

    /* 1. Before the start no port gives data, a flag or a mode */
    for (i = 0U; i < PORTS; i++)
    {
        CHECK(flag_is(&ports[i], FALSE) == TRUE, "Update flag before the start");
        CHECK(read_pattern(&ports[i], 0U) == 2U, "Data before the start");
    }
    CHECK(Rte_Mode_SafeStateMgr_SafetyMode_Mode() == RTE_TRANSITION_SafetyMode, "Mode before the start");

    /* 2. After it every port has the initial value: no sample, no command, and the safe state
     *    is active */
    for (i = 0U; i < PORTS; i++) { ports[i].Write(&pattern[0]); }
    CHECK(Rte_Start() == RTE_E_OK, "Rte_Start");
    for (i = 0U; i < PORTS; i++)
    {
        CHECK(flag_is(&ports[i], FALSE) == TRUE, "Update flag after the start");
        CHECK(ports[i].Receiver[0].Read(&data) == RTE_E_OK, "Initial value not valid");
        CHECK(memcmp(&data, &expected[i], ports[i].Bytes) == 0, "Initial value");
    }
    CHECK(Rte_Mode_VehicleIo_SafetyMode_Mode() == RTE_MODE_SafetyMode_SAFE_STATE, "Initial mode");
    CHECK(Rte_Mode_SafeStateMgr_SafetyMode_Mode() == RTE_MODE_SafetyMode_SAFE_STATE, "Initial mode");
    return PASS;
}

static int test_ports(void)
{
    static const Rte_ModeType_SafetyMode mode[3] = {
        RTE_MODE_SafetyMode_NORMAL, RTE_MODE_SafetyMode_EMERGENCY, RTE_MODE_SafetyMode_SAFE_STATE };
    uint32 i;
    uint32 k;

    /* 3. A receiver gets the last data as often as it reads. The flag shows new data until the
     *    first read. The other ports do not change */
    for (i = 0U; i < PORTS; i++)
    {
        for (k = 0U; k < PORTS; k++) { ports[k].Write(&pattern[1]); (void)read_pattern(&ports[k], 0U); }
        ports[i].Write(&pattern[1]);
        ports[i].Write(&pattern[0]);
        for (k = 0U; k < PORTS; k++)
        {
            CHECK(flag_is(&ports[k], (k == i) ? TRUE : FALSE) == TRUE, "Update flag after a write");
        }
        CHECK(flag_is(&ports[i], TRUE) == TRUE, "Asking for the flag clears it");
        if (ports[i].Receiver[1].Read != NULL)
        {
            CHECK(read_pattern(&ports[i], 1U) == 0U, "Data of the second receiver");
            CHECK(flag_is(&ports[i], TRUE) == TRUE, "The read of one receiver clears the flag of the other");
        }
        CHECK(read_pattern(&ports[i], 0U) == 0U, "Data after a write");
        CHECK(flag_is(&ports[i], FALSE) == TRUE, "Update flag after a read");
        CHECK(read_pattern(&ports[i], 0U) == 0U, "Data of the second read");
        for (k = 0U; k < PORTS; k++)
        {
            CHECK((k == i) || (read_pattern(&ports[k], 0U) == 1U), "Data of another port changed");
        }
    }

    /* 4. Both receivers of the mode see it */
    for (i = 0U; i < 3U; i++)
    {
        CHECK(Rte_Switch_SafetyArbitrator_SafetyMode_Mode(mode[i]) == RTE_E_OK, "Rte_Switch");
        CHECK(Rte_Mode_VehicleIo_SafetyMode_Mode() == mode[i], "Mode of the first receiver");
        CHECK(Rte_Mode_SafeStateMgr_SafetyMode_Mode() == mode[i], "Mode of the second receiver");
    }
    return PASS;
}

/*=====================================================================================
 * Flipped bits
 *====================================================================================*/
static const PortType *used_port;

static void write_used_port(void) { used_port->Write(&pattern[0]); }

static void switch_to_normal(void) { (void)Rte_Switch_SafetyArbitrator_SafetyMode_Mode(RTE_MODE_SafetyMode_NORMAL); }

static int test_flipped_bits(void)
{
    static SimCore_PairsType pairs;
    uint32 i;
    uint32 bit;

    /* 5. Every bit of the data: the receiver gets zeros and an error. Every bit of an update
     *    flag: the data counts as old. The next write repairs both */
    for (i = 0U; i < PORTS; i++)
    {
        used_port = &ports[i];
        SimCore_Record(&pairs, write_used_port);
        CHECK(pairs.Count == (used_port->Bytes + ((used_port->Receiver[0].IsUpdated != NULL) ? 1U : 0U)),
              "Stored bytes of a port");
        for (bit = 0U; bit < SimCore_BitCount(&pairs); bit++)
        {
            const boolean data = (bit < (16U * used_port->Bytes)) ? TRUE : FALSE;

            write_used_port();
            SimCore_FlipBit(&pairs, bit);
            CHECK((data == TRUE) || (flag_is(used_port, FALSE) == TRUE), "Flipped bit of an update flag");
            CHECK(read_pattern(used_port, 0U) == ((data == TRUE) ? 2U : 0U), "Flipped bit of the data");
            if (used_port->Receiver[1].Read != NULL)
            {
                CHECK(read_pattern(used_port, 1U) == ((data == TRUE) ? 2U : 0U), "Flipped bit of the data");
            }
            write_used_port();
            CHECK(read_pattern(used_port, 0U) == 0U, "Port not repaired by the next write");
        }
    }

    /* 6. Every bit of the mode: no receiver takes it for one of the modes */
    SimCore_Record(&pairs, switch_to_normal);
    CHECK(pairs.Count == 1U, "Stored bytes of the mode");
    for (bit = 0U; bit < SimCore_BitCount(&pairs); bit++)
    {
        switch_to_normal();
        SimCore_FlipBit(&pairs, bit);
        CHECK(Rte_Mode_VehicleIo_SafetyMode_Mode() == RTE_TRANSITION_SafetyMode, "Flipped bit of the mode");
        CHECK(Rte_Mode_SafeStateMgr_SafetyMode_Mode() == RTE_TRANSITION_SafetyMode, "Flipped bit of the mode");
    }
    CHECK(SimCore.Errors == 0U, "Too many variables for the model");
    return PASS;
}

/*=====================================================================================
 * Lock against interrupts
 *====================================================================================*/
static uint32 seen_by_interrupt;

static void interrupt_writes(void) { used_port->Write(&pattern[1]); }

static void interrupt_reads(void) { seen_by_interrupt = read_pattern(used_port, 0U); }

/* An interrupt before every byte of an access. Returns the number of accesses with mixed data
 * or with an update flag that does not fit to the data */
static uint32 count_mixed(const PortType *Port, boolean InterruptWrites, boolean LockBroken)
{
    uint32  mixed = 0U;
    uint32  step  = 0U;
    uint32  number;
    boolean came;

    used_port = Port;
    do
    {
        step++;
        SimCore_Start();
        Os_SuspendDepth = 0U;
        Port->Write((InterruptWrites == TRUE) ? &pattern[0] : &pattern[1]);
        SimCore.LockBroken  = LockBroken;
        SimCore.Interrupt   = (InterruptWrites == TRUE) ? interrupt_writes : interrupt_reads;
        SimCore.Steps       = 0U;
        SimCore.InterruptAt = step;
        seen_by_interrupt   = 1U;
        if (InterruptWrites == TRUE)
        {
            /* The reader gets the old or the new data. New data that comes during the read is
             * still marked as new after it */
            number = read_pattern(Port, 0U);
            if (number > 1U) { mixed++; }
            if ((number == 0U) && (SimCore.Steps >= step) &&
                ((flag_is(Port, TRUE) == FALSE) || (read_pattern(Port, 0U) != 1U))) { mixed++; }
        }
        else
        {
            Port->Write(&pattern[0]);
            if (seen_by_interrupt > 1U) { mixed++; }
            if (read_pattern(Port, 0U) != 0U) { mixed++; }
        }
        came = (SimCore.Steps >= step) ? TRUE : FALSE;
        if ((LockBroken == FALSE) && ((SimCore.Primask != 0U) || (Os_SuspendDepth != 0U) || (SimCore.Pending == TRUE)))
        {
            mixed++;
        }
    } while (came == TRUE);
    return mixed;
}

static int test_lock(void)
{
    uint32 i;

    /* 7. With the lock no access gives mixed data. Without it every port that is larger than
     *    a byte does, so the model would find a missing lock */
    for (i = 0U; i < PORTS; i++)
    {
        CHECK(count_mixed(&ports[i], TRUE, FALSE) == 0U, "Mixed data after an interrupt that writes");
        CHECK(count_mixed(&ports[i], FALSE, FALSE) == 0U, "Mixed data in an interrupt that reads");
        CHECK((ports[i].Bytes == 1U) || (count_mixed(&ports[i], TRUE, TRUE) > 0U), "Missing lock not found");
        CHECK((ports[i].Bytes == 1U) || (count_mixed(&ports[i], FALSE, TRUE) > 0U), "Missing lock not found");
    }

    /* 8. Nested calls enable the interrupts with the last one. A caller that had disabled them
     *    before keeps them disabled, and a call too many changes nothing */
    for (i = 0U; i < 2U; i++)
    {
        SimCore_Start();
        Os_SuspendDepth = 0U;
        SimCore.Primask = i;
        SuspendAllInterrupts();
        CHECK(SimCore.Primask == 1U, "Interrupts not disabled");
        SuspendAllInterrupts();
        ResumeAllInterrupts();
        CHECK(SimCore.Primask == 1U, "Interrupts enabled by the inner call");
        ResumeAllInterrupts();
        CHECK(SimCore.Primask == i, "State from before the lock not restored");
        SimCore.Primask = 1U;
        ResumeAllInterrupts();
        CHECK(SimCore.Primask == 1U, "Interrupts enabled without a lock");
        SimCore.Primask = i;
        SuspendAllInterrupts();
        ResumeAllInterrupts();
        CHECK(SimCore.Primask == i, "Lock after a call too many");
    }

    /* 9. Every bit of the two variables of the lock that has flipped before a call has no
     *    effect on it, and on the next one */
    for (i = 0U; i < 64U; i++)
    {
        SimCore_Start();
        if (i < 32U) { Os_SuspendDepth ^= (1UL << i); }
        else         { Os_SavedPrimask ^= (1UL << (i - 32U)); }
        SuspendAllInterrupts();
        CHECK(SimCore.Primask == 1U, "Interrupts not disabled after a flipped bit");
        ResumeAllInterrupts();
        CHECK(SimCore.Primask == 0U, "Interrupts stay disabled after a flipped bit");
        CHECK(Os_SuspendDepth == 0U, "Flipped bit still in the counter of the lock");
    }
    return PASS;
}

int test_rte(void)
{
    SimCore_Start();
    make_patterns();
    if (test_initial_values() != PASS) { return FAIL; }
    if (test_ports() != PASS)          { return FAIL; }
    if (test_flipped_bits() != PASS)   { return FAIL; }
    if (test_lock() != PASS)           { return FAIL; }

    printf("PASS: RTE (initial values, update flags, modes, flipped bits, lock)\n");
    return PASS;
}
