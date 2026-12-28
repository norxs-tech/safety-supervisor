/**
 * =====================================================================================
 * @file        Sbst_March.h
 * @brief       Test of the data memory at the start: March C- after five march elements
 *              with alternating patterns.
 *
 *              Reset_Handler() tests the whole DTCM with it, before the variables have a
 *              value and before anything on the stack is needed. The function is therefore
 *              inline: a call would leave its return address in the memory that the test
 *              overwrites. tools/check_stack.py checks the linked image for that.
 *
 *              Sequence for a memory of N words, w = write, r = read and compare:
 *
 *                for D in 0000FFFF, 00FF00FF, 0F0F0F0F, 33333333, 55555555 (hexadecimal):
 *                  up (w D, w ~D, r ~D, w D, r D)
 *                up (w 0); up (r 0, w 1); up (r 1, w 0); down (r 0, w 1); down (r 1, w 0);
 *                up (r 0)                                    0 and 1: all bits of the word
 *
 *              These are 35 accesses per word: 25 with the patterns and 10 of March C-.
 *              March C- finds stuck bits, bits that change in one direction only, wrong
 *              addresses and coupling between bits of different words. It writes the same
 *              value to all bits of a word, so it cannot find every coupling inside a word.
 *              The five patterns are for these: any two bits of a word have different values
 *              in at least one of them, and both change there in opposite directions.
 *              tests/test_sbst.c shows each of these statements with injected faults.
 *
 *              The first access to every word is a write. A memory with error correction
 *              has valid check bits from then on. At the end all words are zero.
 * @project     Autonomous Safety-Supervisor Gateway (SEooC)
 * @standards   ISO 26262-5 ASIL D (annex D, RAM March test)
 * @author      norxs-lab
 * @copyright   (c) 2026 norxs Technology LLC. All rights reserved.
 *              Contact: contact@norxs.com | https://www.norxs.com/
 * @license     SPDX-License-Identifier: LicenseRef-norxs-RI-1.0
 * =====================================================================================
 */

#ifndef SBST_MARCH_H
#define SBST_MARCH_H

#include "Platform_Types.h"

/* The unit tests put a model of the memory with faults in its place (tests/sim_core.c). On the
 * target the test is a part of Reset_Handler(): a call would need the stack that it overwrites */
#ifdef UNIT_TEST_BUILD
extern uint32 SimCore_ReadRam(const volatile uint32 *Word);
extern void SimCore_WriteRam(volatile uint32 *Word, uint32 Value);
#define SBST_RAM_READ(word)         SimCore_ReadRam(word)
#define SBST_RAM_WRITE(word, value) SimCore_WriteRam((word), (value))
#define SBST_IN_PLACE
#else
#define SBST_RAM_READ(word)         (*(word))
#define SBST_RAM_WRITE(word, value) (*(word) = (value))
#define SBST_IN_PLACE               __attribute__((always_inline))
#endif

/**
 * @brief  Test a memory and leave it with zeros. The old content is lost.
 * @param  Memory [io]  First word.
 * @param  Words  [in]  Number of words.
 * @return Every bit in which a word differed from the expected value: 0 for a memory
 *         without a fault.
 * @req    SSR-OS-004
 */
SBST_IN_PLACE
static inline uint32 Sbst_March(volatile uint32 * const Memory, uint32 Words)
{
    uint32 pattern = 0xFFFFFFFFUL;
    uint32 faults  = 0U;
    uint32 shift;
    uint32 i;

    /* 1. Coupling inside a word. Shift 16 gives 0000FFFF, the last one 55555555 */
    for (shift = 16U; shift > 0U; shift >>= 1U)
    {
        pattern ^= pattern << shift;
        for (i = 0U; i < Words; i++)
        {
            SBST_RAM_WRITE(&Memory[i], pattern);
            SBST_RAM_WRITE(&Memory[i], ~pattern);
            faults |= SBST_RAM_READ(&Memory[i]) ^ ~pattern;
            SBST_RAM_WRITE(&Memory[i], pattern);
            faults |= SBST_RAM_READ(&Memory[i]) ^ pattern;
        }
    }

    /* 2. March C- */
    for (i = 0U; i < Words; i++)
    {
        SBST_RAM_WRITE(&Memory[i], 0x00000000UL);
    }
    for (i = 0U; i < Words; i++)
    {
        faults |= SBST_RAM_READ(&Memory[i]);
        SBST_RAM_WRITE(&Memory[i], 0xFFFFFFFFUL);
    }
    for (i = 0U; i < Words; i++)
    {
        faults |= ~SBST_RAM_READ(&Memory[i]);
        SBST_RAM_WRITE(&Memory[i], 0x00000000UL);
    }
    for (i = Words; i > 0U; i--)
    {
        faults |= SBST_RAM_READ(&Memory[i - 1U]);
        SBST_RAM_WRITE(&Memory[i - 1U], 0xFFFFFFFFUL);
    }
    for (i = Words; i > 0U; i--)
    {
        faults |= ~SBST_RAM_READ(&Memory[i - 1U]);
        SBST_RAM_WRITE(&Memory[i - 1U], 0x00000000UL);
    }
    for (i = 0U; i < Words; i++)
    {
        faults |= SBST_RAM_READ(&Memory[i]);
    }

    return faults;
}

#endif /* SBST_MARCH_H */
