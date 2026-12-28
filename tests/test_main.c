/**
 * =====================================================================================
 * @file        test_main.c
 * @brief       Entry point of the unit tests. Each group is a test of its own in ctest.
 *
 *              The tests run on the host, compiled with AddressSanitizer and
 *              UndefinedBehaviorSanitizer. The hardware watchdog, the HSE, the memory and the
 *              registers of the core, the vehicle and the network have a model in sim_*.c.
 * @project     Autonomous Safety-Supervisor Gateway (SEooC)
 * @standards   ISO 26262-6 ASIL D, AUTOSAR R25-11
 * @author      norxs-lab
 * @copyright   (c) 2026 norxs Technology LLC. All rights reserved.
 *              Contact: contact@norxs.com | https://www.norxs.com/
 * @license     SPDX-License-Identifier: LicenseRef-norxs-RI-1.0
 * =====================================================================================
 */

#include <string.h>
#include "test_support.h"

typedef struct
{
    const char *Option;
    int       (*Run)(void);
    const char *Subject;
} TestGroupType;

static const TestGroupType groups[] = {
    { "--crc-kat",    test_crc_kat,    "CRC-16-CCITT, known answer" },
    { "--e2e-p5",     test_e2e_p5,     "E2E Profile 5" },
    { "--e2e-p22",    test_e2e_p22,    "E2E Profile 22" },
    { "--e2e-null",   test_e2e_null,   "E2E, missing arguments" },
    { "--ipc",        test_ipc,        "ring buffer between the cores" },
    { "--safedata",   test_safe_data,  "variables that are stored twice" },
    { "--wdgm",       test_wdgm,       "watchdog manager and hardware watchdog" },
    { "--dem",        test_dem,        "diagnostic events and freeze frames" },
    { "--sbst",       test_sbst,       "self-test of RAM, vector table and FPU" },
    { "--rte",        test_rte,        "ports, modes and lock of the RTE" },
    { "--dynamics",   test_dynamics,   "check of the sensors, friction" },
    { "--arbitrator", test_arbitrator, "envelope, age of the inputs, release" },
    { "--safestate",  test_safe_state, "controlled stop of the vehicle" },
    { "--os",         test_scheduler,  "start sequence, periods, time base" },
    { "--chain",      test_chain,      "from the network to the actuators, flipped bits" },
    { "--ota",        test_ota,        "decision about the firmware bank" },
    { "--idps",       test_idps,       "SOME/IP firewall" },
    { "--csm",        test_csm,        "requests to the HSE" }
};

int main(int argc, char *argv[])
{
    uint32 i;

    if ((argc == 3) && (strcmp(argv[1], "--trace") == 0)) { return write_traces(argv[2]); }

    for (i = 0U; i < (sizeof(groups) / sizeof(groups[0])); i++)
    {
        if ((argc == 2) && (strcmp(argv[1], groups[i].Option) == 0)) { return groups[i].Run(); }
    }

    printf("Usage: unit_tests <group>\n       unit_tests --trace <folder>\n");
    for (i = 0U; i < (sizeof(groups) / sizeof(groups[0])); i++)
    {
        printf("  %-13s%s\n", groups[i].Option, groups[i].Subject);
    }
    return FAIL;
}
