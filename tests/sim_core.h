/**
 * =====================================================================================
 * @file        sim_core.h
 * @brief       Model of the core: RAM with one fault, the first two entries of the vector
 *              table, the access register of the FPU, the MPU, the calls for the data cache,
 *              and an interrupt or a flipped bit that can come at every byte of an access to a
 *              variable that is stored twice.
 *
 *              Words of the RAM are counted from the first one that is written.
 * @project     Autonomous Safety-Supervisor Gateway (SEooC)
 * @standards   ISO 26262-6 (unit verification)
 * @author      norxs-lab
 * @copyright   (c) 2026 norxs Technology LLC. All rights reserved.
 *              Contact: contact@norxs.com | https://www.norxs.com/
 * @license     SPDX-License-Identifier: LicenseRef-norxs-RI-1.0
 * =====================================================================================
 */

#ifndef SIM_CORE_H
#define SIM_CORE_H

#include "Platform_Types.h"

typedef enum
{
    SIM_RAM_HEALTHY,
    /* A bit of the word Victim */
    SIM_RAM_STUCK_AT_0,
    SIM_RAM_STUCK_AT_1,
    SIM_RAM_NO_RISE,        /**< Does not change from 0 to 1                            */
    SIM_RAM_NO_FALL,        /**< Does not change from 1 to 0                            */
    SIM_RAM_COUPLED,        /**< Is changed by a bit of the word Aggressor              */
    /* The address of the word Victim */
    SIM_RAM_NO_WORD,        /**< Selects no word                                        */
    SIM_RAM_OTHER_WORD,     /**< Selects the word Aggressor                             */
    SIM_RAM_BOTH_AND,       /**< Selects both words, reads give the AND of them         */
    SIM_RAM_BOTH_OR         /**< Selects both words, reads give the OR of them          */
} SimCore_FaultType;

/** @brief State of the aggressor bit that changes the victim bit */
typedef enum { SIM_WHEN_RISING, SIM_WHEN_FALLING, SIM_WHILE_0, SIM_WHILE_1 } SimCore_TriggerType;

typedef enum { SIM_INVERT, SIM_CLEAR, SIM_SET } SimCore_EffectType;

/** @brief A call of Os_CleanDCache() or Os_InvalidateDCache() */
typedef struct
{
    boolean Clean;                      /**< TRUE: written back, FALSE: dropped          */
    const volatile uint8 *Start;
    uint32  Bytes;
    uint32  Watched;                    /**< The word SimCore.Watched points to, at the call */
} SimCore_CacheCallType;

typedef struct
{
    SimCore_FaultType   Fault;
    SimCore_TriggerType Trigger;        /**< Coupled bits                                */
    SimCore_EffectType  Effect;
    uint32 Victim;                      /**< Number of the word                          */
    uint32 VictimBit;                   /**< Mask                                        */
    uint32 Aggressor;
    uint32 AggressorBit;
    uint32 OpenValue;                   /**< Read from an address without a word         */
    uint32 StackPointer;                /**< Entry 0 of the vector table                 */
    uint32 ResetVector;                 /**< Entry 1                                     */
    uint32 Cpacr;
    uint32 Reads;                       /**< Of the RAM                                  */
    uint32 Writes;
    uint32 Errors;                      /**< Entry of the vector table that is not tested */
    Std_ReturnType Mpu;                 /**< Result of Mpu_Init()                        */
    /* Data cache */
    const volatile uint32 *Watched;     /**< Word whose value is kept with each call     */
    SimCore_CacheCallType  Cache[4];    /**< The first calls                             */
    uint32 CacheCalls;
    /* Interrupt */
    void (*Interrupt)(void);            /**< Handler                                     */
    uint32  InterruptAt;                /**< Raised at this step, 0: not raised          */
    uint32  Steps;                      /**< Bytes loaded or stored by SafeData.c        */
    uint32  Primask;                    /**< 1: interrupts disabled                      */
    boolean Pending;                    /**< Raised, waits for its handler               */
    boolean LockBroken;                 /**< TRUE: disabling the interrupts has no effect */
    /* Flipped bit in the byte of an access, right before the access */
    uint32  FlipAt;                     /**< Step, 0: none                               */
    uint32  FlipBit;                    /**< 0 to 7: of the value, 8 to 15: of its inverse */
} SimCore_StateType;

extern SimCore_StateType SimCore;

/** @brief Bytes that are stored twice. */
#define SIM_CORE_MAX_PAIRS  (512U)

typedef struct
{
    struct { volatile uint8 *Value; volatile uint8 *Inverse; } Pair[SIM_CORE_MAX_PAIRS];
    uint32 Count;
} SimCore_PairsType;

/** @brief Healthy core without an interrupt. The next word that is written has the number 0. */
extern void SimCore_Start(void);

/** @brief The handler runs now, or as soon as the interrupts are enabled. */
extern void SimCore_RaiseInterrupt(void (*Handler)(void));

/** @brief Collect the bytes that a function stores or loads, each one once and in the order of
 *         the first access. This gives the variables of a module without their private types. */
extern void SimCore_Record(SimCore_PairsType *Pairs, void (*Function)(void));

/** @brief Memory as before the first store: all bytes of both copies are zero. */
extern void SimCore_Forget(const SimCore_PairsType *Pairs);

/** @brief Store a 32-bit value in both copies, from the byte with the number First on. */
extern void SimCore_StoreWord(const SimCore_PairsType *Pairs, uint32 First, uint32 Word);

/** @brief Number of bits in both copies. */
extern uint32 SimCore_BitCount(const SimCore_PairsType *Pairs);

/** @brief Flip a bit. Bit 0 to 7 of the first byte, 8 to 15 of its inverse, and so on. */
extern void SimCore_FlipBit(const SimCore_PairsType *Pairs, uint32 Bit);

#endif /* SIM_CORE_H */
