#!/usr/bin/env python3
# SPDX-License-Identifier: LicenseRef-norxs-RI-1.0
# =====================================================================================
# check_variables.py: is every variable of the Cortex-M7 image stored twice?
#
# Usage:  python3 tools/check_variables.py <build directory of the M7 target>
#
# Reads the symbols of the linked image, so the variables of the compiler libraries are included.
# Each variable in the memory of the core (DTCM) needs a second one of the same size with the
# name <variable>_Inverse (SafeData.h), or an entry in the table below with the reason why it
# does not need one. The shared memory is outside of this check: a CRC protects its frames.
#
# Exit code 0: no finding. 1: a variable without a second copy and without an entry, or an entry
# for a variable that the image does not have. 2: wrong call or a tool has failed.
#
# (c) 2026 norxs Technology LLC. All rights reserved.
# =====================================================================================
from __future__ import annotations

import pathlib
import subprocess
import sys

IMAGE = "m7_safety_supervisor.elf"
SECOND = "_Inverse"
EXCEPTIONS = {
    "a flipped bit costs one frame, tests/test_chain.c": {"IPC_E2E_CheckState", "IPC_E2E_ProtectState"},
    "the outermost call sets them again, tests/test_scheduler.c": {"Os_SavedPrimask", "Os_SuspendDepth"},
    "a running function finds the difference and asks for the reset": {"__stack_chk_guard"},
    "record for the diagnosis, no function decides with it": {"Dem_EventTable", "Dem_FreezeFrames"},
    "services of the HSE, which the safety chain does not use": {"Csm_FirmwareIds", "Csm_Ready", "Csm_RequestOpen"},
    "port of the integrator, in place of the standby RAM": {"OTA_PortNv"},
    "compiler library, no function of the product reads it": {"__sf", "__stdio_exit_handler", "_impure_data", "_impure_ptr"},
}


def symbols(image: pathlib.Path) -> tuple[dict[str, int], dict[str, tuple[int, int]]]:
    """Addresses of the linker, and address and size of every variable. A name can stand for two static ones."""
    command = ["arm-none-eabi-nm", "--defined-only", "--print-size", str(image)]
    try:
        output = subprocess.run(command, check=True, capture_output=True, text=True).stdout
    except (OSError, subprocess.CalledProcessError) as error:
        print(f"{command[0]}: {getattr(error, 'stderr', '') or error}")
        sys.exit(2)
    addresses, variables = {}, {}
    for line in output.splitlines():
        value, *size, kind, name = line.split()
        if not size:
            addresses[name] = int(value, 16)
        elif kind in "bBdD":
            if name in variables:
                print(f"{name}: two variables have this name")
                sys.exit(1)
            variables[name] = (int(value, 16), int(size[0], 16))
    return addresses, variables


def main() -> int:
    if len(sys.argv) != 2:
        print("Usage: check_variables.py <build directory of the M7 target>")
        return 2
    addresses, variables = symbols(pathlib.Path(sys.argv[1]) / IMAGE)
    start, end = addresses["__dtcm_start"], addresses["__dtcm_end"]
    sizes = {name: size for name, (address, size) in variables.items() if start <= address < end}

    known = set().union(*EXCEPTIONS.values())
    findings = [f"in the table, but not in the image: {name}" for name in sorted(known - sizes.keys())]
    twice = 0
    for name, size in sorted(sizes.items()):
        partner = name.removesuffix(SECOND) if name.endswith(SECOND) else name + SECOND
        if sizes.get(partner) == size:
            twice += name.endswith(SECOND)
        elif name not in known:
            findings.append(f"stored once, or the copies have different sizes: {name}, {size} bytes")

    print(f"{twice} variables stored twice, {len(known)} exceptions:")
    for reason, names in EXCEPTIONS.items():
        print(f"  {', '.join(sorted(names))}: {reason}")
    for finding in findings:
        print(finding)
    print(f"{len(findings)} finding(s)")
    return 1 if findings else 0


if __name__ == "__main__":
    sys.exit(main())
