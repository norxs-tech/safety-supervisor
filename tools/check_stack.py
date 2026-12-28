#!/usr/bin/env python3
# SPDX-License-Identifier: LicenseRef-norxs-RI-1.0
# =====================================================================================
# check_stack.py: need of stack of the Cortex-M7 image, compared with the stack
#
# Usage:  python3 tools/check_stack.py <build directory of the M7 target>
#
# Reads the disassembly of the linked image, so the functions of the compiler libraries are
# included. The result is the longest path of calls from the reset, plus the exceptions that
# can interrupt it. It is an upper bound: all registers and buffers that a function can put
# on the stack are counted, whatever path it takes.
#
# A finding is a function without a fixed frame, a recursion, a call through a pointer, an
# instruction that this program does not know, or a need above the size of the stack in the
# linker script. The frames are compared with the ones that the compiler reports.
#
# The reset handler tests the memory of the stack before it calls main(). It is a finding if it
# reads anything from the stack, or calls another function.
#
# Exit code 0: no finding. 1: findings. 2: wrong call or a tool has failed.
#
# (c) 2026 norxs Technology LLC. All rights reserved.
# =====================================================================================
from __future__ import annotations

import pathlib
import re
import subprocess
import sys

IMAGE = "m7_safety_supervisor.elf"
THREAD = "Reset_Handler"
FIRST_CALL = "main"
# Exceptions by priority: one of each line can interrupt the lines above it
EXCEPTIONS = [
    ["SysTick_Handler", "PendSV_Handler", "SVC_Handler", "Default_Handler"],
    ["MemManage_Handler", "BusFault_Handler", "UsageFault_Handler"],
    ["HardFault_Handler"],
    ["NMI_Handler"],
]
# Pushed by the core at the entry: 26 words with the floating point registers, and one to
# align the stack (ARM DDI 0403E, B1.5.6 and B1.5.7)
EXCEPTION_FRAME = 27 * 4


def run(*command: str) -> str:
    """Returns the output of a tool. Stops the program if the tool fails."""
    try:
        return subprocess.run(command, check=True, capture_output=True, text=True).stdout
    except (OSError, subprocess.CalledProcessError) as error:
        print(f"{command[0]}: {getattr(error, 'stderr', '') or error}")
        sys.exit(2)


class Function:
    """Code of one function with its frame and its calls."""

    def __init__(self, name: str, start: int) -> None:
        self.name, self.start = name, start
        self.end = start
        self.code: list[tuple[int, str, str]] = []      # address, mnemonic, operands
        self.frame = 0
        self.calls: set[Function] = set()
        self.problems: list[str] = []

    def stays_inside(self, index: int) -> bool:
        """True if the jump at this index is one of a switch: a table of addresses of this function is behind it."""
        table = []
        for _, word, value in self.code[index + 1:]:
            if word == ".word":
                table.append(int(value, 16) & ~1)
            elif word != "nop" or table:
                break
        return bool(table) and all(self.start <= entry < self.end for entry in table)


def registers(text: str) -> int:
    """Number of registers in a list such as r4, r5, lr or d8-d9."""
    count = 0
    for part in text.split(","):
        limits = re.fullmatch(r"\s*[a-z]+(\d+)-[a-z]+(\d+)\s*", part)
        count += int(limits[2]) - int(limits[1]) + 1 if limits else 1
    return count


def pushed(mnemonic: str, operands: str) -> int | None:
    """Bytes that an instruction puts on the stack, None if the number is not fixed."""
    base = mnemonic.removesuffix(".w").removesuffix(".n")
    if base in ("push", "vpush") or (base in ("stmdb", "vstmdb") and operands.startswith("sp!")):
        content = operands[operands.index("{") + 1:operands.index("}")]
        return registers(content) * (8 if content.lstrip().startswith("d") else 4)
    if base in ("ldmia", "vldmia") and operands.startswith("sp!"):
        return 0
    before = re.search(r"\[sp, #-(\d+)\]!", operands)
    if before:
        return int(before[1])
    if re.match(r"sp\b", operands):
        amount = re.fullmatch(r"sp, (?:sp, )?#(\d+)", operands)
        if base in ("sub", "subw") and amount:
            return int(amount[1])
        if not (base in ("add", "addw") and amount):
            return None
    return 0


def read_functions(text: str) -> list[Function]:
    """Functions of the disassembly in the order of their addresses."""
    functions: list[Function] = []
    for line in text.splitlines():
        head = re.fullmatch(r"([0-9a-f]+) <([^>]+)>:", line)
        body = re.fullmatch(r"\s*([0-9a-f]+):\s+(\S+)(?:\s+(.*))?", line.split("@")[0].rstrip())
        if head:
            functions.append(Function(head[2], int(head[1], 16)))
        elif body and functions:
            functions[-1].code.append((int(body[1], 16), body[2], (body[3] or "").strip()))
            functions[-1].end = int(body[1], 16) + 2
    return functions


def analyze(function: Function, by_address: dict[int, Function]) -> None:
    """Fills in the frame, the calls and the problems of a function."""
    for index, (address, mnemonic, operands) in enumerate(function.code):
        place = f"{function.name}, {address:x}: {mnemonic} {operands}"
        if mnemonic.startswith("."):
            continue                                        # constant between the instructions
        size = pushed(mnemonic, operands)
        if size is None:
            function.problems.append(f"no fixed frame: {place}")
        else:
            function.frame += size

        target = re.search(r"([0-9a-f]+) <([^>+]+)(\+0x[0-9a-f]+)?>$", operands)
        if re.fullmatch(r"b[a-z]{0,3}(\.[nw])?|cbn?z", mnemonic) and target:
            # bl and bl with a condition (bleq) are calls, and so is a jump into another function
            goal = by_address.get(int(target[1], 16) - int(target[3] or "0", 16))
            if goal is None:
                function.problems.append(f"unknown target: {place}")
            elif goal is not function or re.fullmatch(r"bl([a-z]{2})?", mnemonic):
                function.calls.add(goal)
        elif mnemonic in ("bx", "blx") and operands != "lr":
            function.problems.append(f"call through a pointer: {place}")
        elif mnemonic.startswith("ldr") and re.match(r"pc\b", operands):
            if operands != "pc, [sp], #4" and not function.stays_inside(index):     # the first one is a return
                function.problems.append(f"jump out of the function: {place}")
        elif re.match(r"pc\b", operands) or mnemonic == "svc" or (mnemonic == "msr" and not operands.startswith("PRIMASK,")):
            function.problems.append(f"not known to this program: {place}")


def check_reset(function: Function) -> None:
    """Before main() the test of the memory overwrites the stack. A register that is put there is lost."""
    for address, mnemonic, operands in function.code:
        base = mnemonic.removesuffix(".w").removesuffix(".n")
        if (re.search(r"\bsp\b", operands) or base in ("pop", "vpop")) and base not in ("push", "vpush"):
            function.problems.append(f"use of the stack before main(): {function.name}, {address:x}: {mnemonic} {operands}")
    for call in function.calls:
        if call.name != FIRST_CALL:
            function.problems.append(f"call before main(): {call.name}")


Path = list[tuple[str, int]]


def deepest(function: Function, path: list[Function], known: dict[Function, tuple[int, Path]],
            findings: set[str]) -> tuple[int, Path]:
    """Need of a function with everything it calls, and the path with the greatest need."""
    if function in path:
        names = [entry.name for entry in path[path.index(function):]] + [function.name]
        findings.add("recursion: " + " > ".join(names))
        return 0, []
    if function not in known:
        need = 0
        below: Path = []
        for call in sorted(function.calls, key=lambda entry: entry.start):
            size, longest = deepest(call, [*path, function], known, findings)
            if size > need:
                need, below = size, longest
        known[function] = (function.frame + need, [(function.name, function.frame), *below])
    return known[function]


def compare(build: pathlib.Path, functions: list[Function], findings: set[str]) -> int:
    """Compares the frames with the stack usage files of the compiler."""
    image: dict[str, set[int]] = {}
    for function in functions:
        image.setdefault(function.name, set()).add(function.frame)
    compared = 0
    files = sorted(build.rglob("*.su"))
    for file in files:
        for line in file.read_text(encoding="utf-8").splitlines():
            place, size, kind = line.split("\t")
            name = place.rsplit(":", 1)[1]
            if kind != "static":
                findings.add(f"no fixed frame: {name}, {kind}")
            if name in image:
                compared += 1
                if max(image[name]) < int(size):
                    findings.add(f"frame of {name}: {max(image[name])} bytes in the image, {size} by the compiler")
    if not compared:
        findings.add("no stack usage file of the compiler")
    return compared


def main() -> int:
    if len(sys.argv) != 2:
        print("Usage: check_stack.py <build directory of the M7 target>")
        return 2
    build = pathlib.Path(sys.argv[1])
    functions = read_functions(run("arm-none-eabi-objdump", "-d", "--no-show-raw-insn", str(build / IMAGE)))
    symbols = {name: int(value, 16) for value, _, name in
               (line.split() for line in run("arm-none-eabi-nm", "--defined-only", str(build / IMAGE)).splitlines())}
    by_address = {function.start: function for function in functions}
    by_name = {function.name: function for function in functions}
    for function in functions:
        analyze(function, by_address)
    check_reset(by_name[THREAD])

    findings: set[str] = set()
    known: dict[Function, tuple[int, Path]] = {}
    size = symbols["__stack_top"] - symbols["__stack_limit"]
    total, path = deepest(by_name[THREAD], [], known, findings)
    print("Longest path:")
    for name, frame in path:
        print(f"  {frame:6}  {name}")
    for level in EXCEPTIONS:
        need, below = max((deepest(by_name[name], [], known, findings) for name in level), key=lambda entry: entry[0])
        total += EXCEPTION_FRAME + need
        print(f"  {EXCEPTION_FRAME + need:6}  exception: {' > '.join(name for name, _ in below)}")

    # Functions that no path reaches are checked as well: an integrator may call them
    for function in functions:
        deepest(function, [], known, findings)
        findings.update(function.problems)
    compared = compare(build, functions, findings)

    print(f"Need {total} bytes, stack {size} bytes, {len(functions)} functions, {compared} frames compared")
    if total > size:
        findings.add(f"the stack is too small by {total - size} bytes")
    for finding in sorted(findings):
        print(finding)
    print(f"{len(findings)} finding(s)")
    return 1 if findings else 0


if __name__ == "__main__":
    sys.exit(main())
