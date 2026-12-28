/**
 * =====================================================================================
 * @file        sim_core.c
 * @brief       Model of the core for the unit tests.
 * @project     Autonomous Safety-Supervisor Gateway (SEooC)
 * @standards   ISO 26262-6 (unit verification)
 * @author      norxs-lab
 * @copyright   (c) 2026 norxs Technology LLC. All rights reserved.
 *              Contact: contact@norxs.com | https://www.norxs.com/
 * @license     SPDX-License-Identifier: LicenseRef-norxs-RI-1.0
 * =====================================================================================
 */

#include <stddef.h>
#include "sim_core.h"
#include "Mpu_S32G_M7.h"
#include "Os.h"

/* Seen by Sbst.c in the place of the linker symbols and registers */
extern const uint32 SimCore_StackTop;
extern const uint32 SimCore_ResetHandler;
uint32 SimCore_ReadRam(const volatile uint32 *Word);
void SimCore_WriteRam(volatile uint32 *Word, uint32 Value);
uint32 SimCore_ReadVector(uint32 Index);
uint32 SimCore_ReadCpacr(void);

/* Seen by SafeData.c and Os.c */
void SimCore_Step(const volatile uint8 *Value, const volatile uint8 *Inverse);
uint32 SimCore_DisableInterrupts(void);
void SimCore_RestoreInterrupts(uint32 Primask);

const uint32 SimCore_StackTop     = 0x20010000U;
const uint32 SimCore_ResetHandler = 0x34100400U;

SimCore_StateType SimCore;

static volatile uint32   *SimCore_Memory;       /* Word 0 */
static SimCore_PairsType *SimCore_Recording;    /* NULL: nothing is recorded */

void SimCore_Start(void)
{
    SimCore_Memory = NULL;
    SimCore = (SimCore_StateType){
        .Fault = SIM_RAM_HEALTHY, .StackPointer = SimCore_StackTop,
        .ResetVector = SimCore_ResetHandler | 1U, .Cpacr = 0x00F00000U, .Mpu = E_OK };
}

/*=====================================================================================
 * RAM
 *====================================================================================*/

/* A coupled bit after a write. Before is the value of the word Aggressor before it */
static void disturb(uint32 Before)
{
    volatile uint32 * const victim = &SimCore_Memory[SimCore.Victim];
    const boolean was = ((Before & SimCore.AggressorBit) != 0U) ? TRUE : FALSE;
    const boolean now = ((SimCore_Memory[SimCore.Aggressor] & SimCore.AggressorBit) != 0U) ? TRUE : FALSE;
    boolean active = FALSE;

    switch (SimCore.Trigger)
    {
        case SIM_WHEN_RISING:  active = ((was == FALSE) && (now == TRUE)) ? TRUE : FALSE; break;
        case SIM_WHEN_FALLING: active = ((was == TRUE) && (now == FALSE)) ? TRUE : FALSE; break;
        case SIM_WHILE_0:      active = (now == FALSE) ? TRUE : FALSE;                    break;
        case SIM_WHILE_1:      active = now;                                              break;
        default:               SimCore.Errors++;                                          break;
    }

    if (active == TRUE)
    {
        if (SimCore.Effect == SIM_INVERT)     { *victim ^= SimCore.VictimBit; }
        else if (SimCore.Effect == SIM_CLEAR) { *victim &= ~SimCore.VictimBit; }
        else                                  { *victim |= SimCore.VictimBit; }
    }
}

static void store(uint32 Number, uint32 Value)
{
    const uint32 before = SimCore_Memory[Number];
    const uint32 aggressor = SimCore_Memory[SimCore.Aggressor];
    uint32       after  = Value;

    if (Number == SimCore.Victim)
    {
        if (SimCore.Fault == SIM_RAM_STUCK_AT_0)      { after &= ~SimCore.VictimBit; }
        else if (SimCore.Fault == SIM_RAM_STUCK_AT_1) { after |= SimCore.VictimBit; }
        else if (SimCore.Fault == SIM_RAM_NO_RISE)    { after &= before | ~SimCore.VictimBit; }
        else if (SimCore.Fault == SIM_RAM_NO_FALL)    { after |= before & SimCore.VictimBit; }
        else                                          { /* The word takes the value */ }
    }
    SimCore_Memory[Number] = after;

    if (SimCore.Fault == SIM_RAM_COUPLED) { disturb(aggressor); }
}

void SimCore_WriteRam(volatile uint32 *Word, uint32 Value)
{
    uint32 number;

    if (SimCore_Memory == NULL) { SimCore_Memory = Word; }
    number = (uint32)(Word - SimCore_Memory);
    SimCore.Writes++;

    if ((number != SimCore.Victim) || (SimCore.Fault < SIM_RAM_NO_WORD))
    {
        store(number, Value);
    }
    else if (SimCore.Fault != SIM_RAM_NO_WORD)
    {
        store(SimCore.Aggressor, Value);
        if (SimCore.Fault != SIM_RAM_OTHER_WORD) { store(number, Value); }
    }
    else
    {
        /* No word takes the value */
    }
}

uint32 SimCore_ReadRam(const volatile uint32 *Word)
{
    uint32 value = *Word;

    SimCore.Reads++;
    if ((SimCore_Memory != NULL) && (Word == &SimCore_Memory[SimCore.Victim]))
    {
        const uint32 other = SimCore_Memory[SimCore.Aggressor];

        if (SimCore.Fault == SIM_RAM_NO_WORD)         { value = SimCore.OpenValue; }
        else if (SimCore.Fault == SIM_RAM_OTHER_WORD) { value = other; }
        else if (SimCore.Fault == SIM_RAM_BOTH_AND)   { value &= other; }
        else if (SimCore.Fault == SIM_RAM_BOTH_OR)    { value |= other; }
        else                                          { /* Value of the word */ }
    }
    return value;
}

/*=====================================================================================
 * Data cache
 *====================================================================================*/
static void keep_call(boolean Clean, const volatile uint8 *Start, uint32 Bytes)
{
    if (SimCore.CacheCalls < 4U)
    {
        SimCore.Cache[SimCore.CacheCalls] = (SimCore_CacheCallType){
            .Clean = Clean, .Start = Start, .Bytes = Bytes,
            .Watched = (SimCore.Watched != NULL) ? *SimCore.Watched : 0U };
    }
    SimCore.CacheCalls++;
}

void Os_CleanDCache(const volatile uint8 *Start, uint32 Bytes)
{
    keep_call(TRUE, Start, Bytes);
}

void Os_InvalidateDCache(const volatile uint8 *Start, uint32 Bytes)
{
    keep_call(FALSE, Start, Bytes);
}

/*=====================================================================================
 * Interrupts
 *====================================================================================*/

/* Runs the handler of a raised interrupt, unless the interrupts are disabled */
static void deliver(void)
{
    if ((SimCore.Pending == TRUE) && ((SimCore.Primask == 0U) || (SimCore.LockBroken == TRUE)))
    {
        SimCore.Pending = FALSE;
        SimCore.Interrupt();
    }
}

void SimCore_RaiseInterrupt(void (*Handler)(void))
{
    SimCore.Interrupt = Handler;
    SimCore.Pending   = TRUE;
    deliver();
}

/* The product declares the bytes of a load as read-only. They are variables */
static void record(const volatile uint8 *Value, const volatile uint8 *Inverse)
{
    uint32 i = 0U;

    while ((i < SimCore_Recording->Count) && (SimCore_Recording->Pair[i].Value != Value)) { i++; }

    if (i == SIM_CORE_MAX_PAIRS)
    {
        SimCore.Errors++;
    }
    else if (i == SimCore_Recording->Count)
    {
        SimCore_Recording->Pair[i].Value   = (volatile uint8 *)Value;
        SimCore_Recording->Pair[i].Inverse = (volatile uint8 *)Inverse;
        SimCore_Recording->Count++;
    }
    else
    {
        /* Recorded before */
    }
}

void SimCore_Record(SimCore_PairsType *Pairs, void (*Function)(void))
{
    Pairs->Count      = 0U;
    SimCore_Recording = Pairs;
    Function();
    SimCore_Recording = NULL;
}

void SimCore_Forget(const SimCore_PairsType *Pairs)
{
    uint32 i;

    for (i = 0U; i < Pairs->Count; i++)
    {
        *Pairs->Pair[i].Value   = 0U;
        *Pairs->Pair[i].Inverse = 0U;
    }
}

void SimCore_StoreWord(const SimCore_PairsType *Pairs, uint32 First, uint32 Word)
{
    uint32 i;

    for (i = 0U; i < 4U; i++)
    {
        *Pairs->Pair[First + i].Value   = (uint8)(Word >> (8U * i));
        *Pairs->Pair[First + i].Inverse = (uint8)(~Word >> (8U * i));
    }
}

uint32 SimCore_BitCount(const SimCore_PairsType *Pairs)
{
    return Pairs->Count * 16U;
}

/* Bit 0 to 7 of the value, 8 to 15 of its inverse */
static void flip(volatile uint8 *Value, volatile uint8 *Inverse, uint32 Bit)
{
    const uint8 mask = (uint8)(1U << (Bit % 8U));

    if (Bit < 8U) { *Value ^= mask; }
    else          { *Inverse ^= mask; }
}

void SimCore_FlipBit(const SimCore_PairsType *Pairs, uint32 Bit)
{
    flip(Pairs->Pair[Bit / 16U].Value, Pairs->Pair[Bit / 16U].Inverse, Bit % 16U);
}

void SimCore_Step(const volatile uint8 *Value, const volatile uint8 *Inverse)
{
    if (SimCore_Recording != NULL) { record(Value, Inverse); }

    SimCore.Steps++;
    if (SimCore.Steps == SimCore.FlipAt)
    {
        flip((volatile uint8 *)Value, (volatile uint8 *)Inverse, SimCore.FlipBit);
    }
    if (SimCore.Steps == SimCore.InterruptAt)
    {
        SimCore.Pending = TRUE;
        deliver();
    }
}

uint32 SimCore_DisableInterrupts(void)
{
    const uint32 primask = SimCore.Primask;

    SimCore.Primask = 1U;
    return primask;
}

/* The register has one bit. The others of the written word have no effect */
void SimCore_RestoreInterrupts(uint32 Primask)
{
    SimCore.Primask = Primask & 1U;
    deliver();
}

/*=====================================================================================
 * Vector table, FPU and MPU
 *====================================================================================*/
Std_ReturnType Mpu_Init(void)
{
    return SimCore.Mpu;
}

uint32 SimCore_ReadVector(uint32 Index)
{
    if (Index > 1U) { SimCore.Errors++; }

    return (Index == 0U) ? SimCore.StackPointer : SimCore.ResetVector;
}

uint32 SimCore_ReadCpacr(void)
{
    return SimCore.Cpacr;
}
