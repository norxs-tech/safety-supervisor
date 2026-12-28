/**
 * =====================================================================================
 * @file        test_sbst.c
 * @brief       Unit tests of the start-up self-test. sim_core.c has a model of the RAM, of
 *              the vector table and of the access register of the FPU, so every fault that
 *              the self-test has to find can be set.
 * @project     Autonomous Safety-Supervisor Gateway (SEooC)
 * @standards   ISO 26262-6 (unit verification)
 * @author      norxs-lab
 * @copyright   (c) 2026 norxs Technology LLC. All rights reserved.
 *              Contact: contact@norxs.com | https://www.norxs.com/
 * @license     SPDX-License-Identifier: LicenseRef-norxs-RI-1.0
 * =====================================================================================
 */

#include "test_support.h"
#include "sim_core.h"
#include "Sbst.h"
#include "Sbst_March.h"

#define WORDS            (4U)       /* All pairs of words: neighbors and distant ones     */
#define BITS             (32U)
#define COUPLINGS        (10U)

static volatile uint32 TestRegion[WORDS];

static const struct { SimCore_TriggerType Trigger; SimCore_EffectType Effect; } Couplings[COUPLINGS] = {
    { SIM_WHEN_RISING,  SIM_INVERT }, { SIM_WHEN_RISING,  SIM_CLEAR }, { SIM_WHEN_RISING,  SIM_SET },
    { SIM_WHEN_FALLING, SIM_INVERT }, { SIM_WHEN_FALLING, SIM_CLEAR }, { SIM_WHEN_FALLING, SIM_SET },
    { SIM_WHILE_0,      SIM_CLEAR },  { SIM_WHILE_0,      SIM_SET },
    { SIM_WHILE_1,      SIM_CLEAR },  { SIM_WHILE_1,      SIM_SET } };

static void start_with_fault(SimCore_FaultType Fault, uint32 Victim, uint32 VictimBit)
{
    SimCore_Start();
    SimCore.Fault     = Fault;
    SimCore.Victim    = Victim;
    SimCore.VictimBit = (uint32)1U << VictimBit;
}

static boolean fault_found(void)
{
    return (Sbst_March(TestRegion, WORDS) != 0U) ? TRUE : FALSE;
}

/* One coupling between two bits, which may be in the same word */
static boolean coupling_found(uint32 Type, uint32 Aggressor, uint32 AggressorBit,
                              uint32 Victim, uint32 VictimBit)
{
    start_with_fault(SIM_RAM_COUPLED, Victim, VictimBit);
    SimCore.Trigger      = Couplings[Type].Trigger;
    SimCore.Effect       = Couplings[Type].Effect;
    SimCore.Aggressor    = Aggressor;
    SimCore.AggressorBit = (uint32)1U << AggressorBit;
    return fault_found();
}

static int test_march(void)
{
    uint32 i;

    /* 1. Healthy RAM passes with 35 accesses to each word, and is zero afterwards */
    SimCore_Start();
    for (i = 0U; i < WORDS; i++) { TestRegion[i] = 0xA5A5A5A5UL; }
    CHECK(Sbst_March(TestRegion, WORDS) == 0U, "Fault reported in healthy RAM");
    for (i = 0U; i < WORDS; i++) { CHECK(TestRegion[i] == 0U, "Region is not zero after the test"); }
    CHECK((SimCore.Reads == (15U * WORDS)) && (SimCore.Writes == (20U * WORDS)), "Number of accesses");

    /* 2. A part of the region: the words around it do not change */
    for (i = 0U; i < WORDS; i++) { TestRegion[i] = 0xA5A5A5A5UL; }
    SimCore_Start();
    CHECK(Sbst_March(&TestRegion[1], WORDS - 2U) == 0U, "Fault reported in healthy RAM");
    CHECK((TestRegion[0] == 0xA5A5A5A5UL) && (TestRegion[WORDS - 1U] == 0xA5A5A5A5UL), "Word outside of the region changed");
    CHECK((TestRegion[1] == 0U) && (TestRegion[WORDS - 2U] == 0U), "Region is not zero after the test");
    CHECK(Sbst_March(TestRegion, 0U) == 0U, "Fault reported in an empty region");
    CHECK(TestRegion[0] == 0xA5A5A5A5UL, "Word of an empty region changed");

    /* 3. Every single bit that is stuck, or changes in one direction only. The result names it */
    for (i = 0U; i < (4U * WORDS * BITS); i++)
    {
        static const SimCore_FaultType single[4] = {
            SIM_RAM_STUCK_AT_0, SIM_RAM_STUCK_AT_1, SIM_RAM_NO_RISE, SIM_RAM_NO_FALL };

        start_with_fault(single[i % 4U], i / (4U * BITS), (i / 4U) % BITS);
        CHECK(Sbst_March(TestRegion, WORDS) == SimCore.VictimBit, "Faulty bit not found");
    }
    return PASS;
}

static int test_addresses(void)
{
    static const SimCore_FaultType pair[3] = { SIM_RAM_OTHER_WORD, SIM_RAM_BOTH_AND, SIM_RAM_BOTH_OR };
    uint32 i;

    /* An address that selects no word, another word, or a second word as well */
    for (i = 0U; i < (3U * WORDS * WORDS); i++)
    {
        start_with_fault(pair[i % 3U], (i / 3U) % WORDS, 0U);
        SimCore.Aggressor = i / (3U * WORDS);
        if (SimCore.Aggressor != SimCore.Victim) { CHECK(fault_found() == TRUE, "Wrong address not found"); }
    }
    for (i = 0U; i < WORDS; i++)
    {
        start_with_fault(SIM_RAM_NO_WORD, i, 0U);
        CHECK(fault_found() == TRUE, "Address without a word not found");
        start_with_fault(SIM_RAM_NO_WORD, i, 0U);
        SimCore.OpenValue = 0xFFFFFFFFU;
        CHECK(fault_found() == TRUE, "Address without a word not found");
    }
    return PASS;
}

static int test_coupling(void)
{
    uint32 type;
    uint32 i;

    /* Every pair of bits, in two different words and in the same one */
    for (type = 0U; type < COUPLINGS; type++)
    {
        for (i = 0U; i < (WORDS * WORDS * BITS * BITS); i++)
        {
            const uint32 aggressor    = i / (WORDS * BITS * BITS);
            const uint32 aggressorBit = (i / BITS) % BITS;
            const uint32 victim       = (i / (BITS * BITS)) % WORDS;
            const uint32 victimBit    = i % BITS;

            if ((aggressor != victim) || (aggressorBit != victimBit))
            {
                CHECK(coupling_found(type, aggressor, aggressorBit, victim, victimBit) == TRUE, "Coupling not found");
            }
        }
    }
    return PASS;
}

static int test_run(void)
{
    uint32 i;

    /* 1. A healthy core */
    SimCore_Start();
    CHECK(Sbst_Run() == SBST_OK, "Healthy core refused");

    /* 2. Every changed bit of the initial stack pointer and of the reset vector */
    for (i = 0U; i < BITS; i++)
    {
        SimCore_Start();
        SimCore.StackPointer ^= (uint32)1U << i;
        CHECK(Sbst_Run() == SBST_E_VECTOR_TABLE, "Wrong stack pointer accepted");
        SimCore_Start();
        SimCore.ResetVector ^= (uint32)1U << i;
        CHECK(Sbst_Run() == SBST_E_VECTOR_TABLE, "Wrong reset vector accepted");
    }

    /* 3. The FPU needs both coprocessors with full access. The other bits do not matter */
    for (i = 0U; i < BITS; i++)
    {
        SimCore_Start();
        SimCore.Cpacr = 0xFFFFFFFFU ^ ((uint32)1U << i);
        CHECK(Sbst_Run() == (((i >= 20U) && (i <= 23U)) ? SBST_E_FPU : SBST_OK), "Access to the FPU");
    }

    /* 4. With both faults the first check decides */
    SimCore_Start();
    SimCore.ResetVector = 0U;
    SimCore.Cpacr       = 0U;
    CHECK(Sbst_Run() == SBST_E_VECTOR_TABLE, "Order of the checks");
    CHECK(SimCore.Errors == 0U, "Wrong access to the vector table");
    return PASS;
}

int test_sbst(void)
{
    if (test_march() != PASS)     { return FAIL; }
    if (test_addresses() != PASS) { return FAIL; }
    if (test_coupling() != PASS)  { return FAIL; }
    if (test_run() != PASS)       { return FAIL; }

    printf("PASS: SBST (RAM faults, addresses, coupling, vector table, FPU)\n");
    return PASS;
}
