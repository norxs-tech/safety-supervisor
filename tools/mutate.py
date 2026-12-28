#!/usr/bin/env python3
# SPDX-License-Identifier: LicenseRef-norxs-RI-1.0
# =====================================================================================
# mutate.py: do the unit tests notice a wrong condition?
#
# Usage:  python3 tools/mutate.py [part of a file name]
#
# Coverage shows that a condition has been exercised. This program shows that a test depends
# on it. Every condition in the functions of the modules with unit tests is replaced by true
# and by false, one at a time, and the tests run again. Headers with functions are included. A
# test group that fails, crashes or does not end has noticed the replacement. The exceptions are
# the rows of the table under "Check of the tests" in docs/COVERAGE_DEVIATIONS.md.
#
# Exit code 0: every replacement is noticed, except for the listed ones. 1: one is not noticed
# and not listed, or a listed one is noticed. 2: the program without a replacement fails,
# or the source has a comparison that this program does not reach.
#
# (c) 2026 norxs Technology LLC. All rights reserved.
# =====================================================================================
from __future__ import annotations

import concurrent.futures
import os
import pathlib
import re
import subprocess
import sys
import tempfile
from collections.abc import Iterable
from typing import NamedTuple

ROOT = pathlib.Path(__file__).resolve().parent.parent
RECORD = ROOT / "docs" / "COVERAGE_DEVIATIONS.md"
SECTION = "## Check of the tests"
VALUES = {"true": "(1 == 1)", "false": "(1 == 0)"}
SANITIZERS = "-fsanitize=address,undefined"
FLAGS = ["-std=c11", "-O0", "-w", SANITIZERS, "-fno-sanitize-recover=all", "-DUNIT_TEST_BUILD", "-D_POSIX_C_SOURCE=200809L"]
# The test run in CI also looks for memory leaks and for pointers to the variables of a function
# that has ended. Here both checks would only cost time, the second one twenty times the rest
ENVIRONMENT = os.environ | {"ASAN_OPTIONS": "detect_leaks=0:detect_stack_use_after_return=0"}
TIME_LIMIT_S = 20
COMPARISON = re.compile(r"==|!=|(?<!<)<=|(?<!>)>=|&&|\|\||(?<!<)<(?!<)|(?<![>-])>(?!>)")


class Condition(NamedTuple):
    """A condition of a source file."""

    file: str
    line: int
    start: int
    end: int
    code: str


def blank(text: str) -> str:
    """Comments, strings, preprocessor lines and the checks of the compiler become blanks. All
    positions stay."""

    def spaces(match: re.Match[str]) -> str:
        return re.sub(r"[^\n]", " ", match.group())

    text = re.sub(r'/\*.*?\*/|//[^\n]*|"(?:\\.|[^"\\])*"', spaces, text, flags=re.DOTALL)
    text = re.sub(r"\b_Static_assert\s*\([^;]*;", spaces, text)
    return re.sub(r"^[ \t]*#(?:[^\n]*\\\n)*[^\n]*", spaces, text, flags=re.MULTILINE)


def matching(text: str, start: int, step: int = 1) -> int:
    """Position of the parenthesis that belongs to the one at start."""
    depth = 0
    position = start
    while True:
        depth += {"(": 1, ")": -1}.get(text[position], 0)
        if depth == 0:
            return position
        position += step


def atoms(text: str, start: int, end: int) -> list[tuple[int, int]]:
    """The conditions of a decision: its parts between && and ||."""
    while text[start].isspace():
        start += 1
    while text[end - 1].isspace():
        end -= 1
    parts = []
    depth = 0
    last = start
    for position in range(start, end):
        depth += {"(": 1, "[": 1, ")": -1, "]": -1}.get(text[position], 0)
        if depth == 0 and text[position : position + 2] in ("&&", "||"):
            parts.append((last, position))
            last = position + 2
    if parts:
        return [atom for part in [*parts, (last, end)] for atom in atoms(text, *part)]
    first = start + 1 if text[start] == "!" else start
    if text[first] == "(" and matching(text, first) == end - 1:
        return atoms(text, first + 1, end - 1)
    return [(start, end)]


def decisions(text: str) -> list[tuple[int, int]]:
    """The expressions that decide in if, while, for and ?: of a text without comments."""
    found = []
    for match in re.finditer(r"\b(if|while|for)\s*\(", text):
        begin, end = match.end(), matching(text, match.end() - 1)
        if match[1] == "for":
            begin = text.index(";", begin) + 1
            end = text.index(";", begin)
        found.append((begin, end))
    for match in re.finditer(r"\)\s*\?", text):
        found.append((matching(text, match.start(), -1) + 1, match.start()))
    return [(begin, end) for begin, end in found if text[begin:end].strip()]


def conditions(name: str) -> list[Condition]:
    """All conditions of a file. Stops the program if a comparison is outside of them."""
    original = (ROOT / name).read_text(encoding="utf-8")
    text = blank(original)
    rest = text
    places = set()
    for begin, end in decisions(text):
        places.update(atoms(text, begin, end))
        rest = rest[:begin] + re.sub(r"[^\n]", " ", rest[begin:end]) + rest[end:]
    for match in COMPARISON.finditer(rest):
        sys.exit(f"{name}:{rest.count(chr(10), 0, match.start()) + 1}: comparison outside of a decision")
    return [
        Condition(name, text.count("\n", 0, start) + 1, start, end, " ".join(original[start:end].split()))
        for start, end in sorted(places)
    ]


class Build:
    """The unit tests as CMakeLists.txt describes them, compiled file by file."""

    def __init__(self, folder: pathlib.Path) -> None:
        cmake = (ROOT / "CMakeLists.txt").read_text(encoding="utf-8")
        tests = cmake[cmake.index("add_executable(unit_tests") :]
        folders = tests[tests.index("target_include_directories(unit_tests") :]
        self.files: list[str] = re.findall(r"(?:src|tests)/\S+\.c", tests[: tests.index(")")])
        self.include = [f"-I{ROOT / name}" for name in re.findall(r"^\s+([\w/]+)$", folders[: folders.index(")")], re.MULTILINE)]
        self.groups: list[str] = re.findall(r"COMMAND unit_tests (--\S+)\)", tests)
        self.objects = {name: folder / (name.replace("/", "_") + ".o") for name in self.files}

    def compile(self, source: pathlib.Path, name: str, output: pathlib.Path) -> None:
        """Compiles a file. Changed headers are next to the output, and an include with a relative path
        starts where the original file is."""
        folders = [f"-I{output.parent}", *self.include, f"-I{(ROOT / name).parent}"]
        subprocess.run(["gcc", *FLAGS, *folders, "-c", str(source), "-o", str(output)], check=True)

    def headers(self) -> list[str]:
        """Headers with conditions. A file of the test program has to include each of them."""
        names = [str(path.relative_to(ROOT)) for path in sorted(ROOT.glob("src/**/*.h"))]
        return [name for name in names if conditions(name)]

    def users(self, name: str) -> list[str]:
        """Files that change with a file: itself, or the ones that include a header."""
        if name.endswith(".c"):
            return [name]
        line = f'#include "{pathlib.Path(name).name}"'
        found = [file for file in self.files if line in (ROOT / file).read_text(encoding="utf-8")]
        if not found:
            sys.exit(f"{name}: conditions in a header that the unit tests do not include")
        return found

    def link(self, objects: Iterable[pathlib.Path], program: pathlib.Path) -> None:
        """Links the test program."""
        command = ["gcc", SANITIZERS, *map(str, objects), "-lm", "-lpthread", "-o", str(program)]
        subprocess.run(command, check=True)

    def failing_group(self, program: pathlib.Path) -> str | None:
        """Runs the test groups up to the first one that fails. None if all of them pass."""
        for group in self.groups:
            try:
                result = subprocess.run(
                    [str(program), group], capture_output=True, check=False, timeout=TIME_LIMIT_S, env=ENVIRONMENT
                )
            except subprocess.TimeoutExpired:
                return group
            if result.returncode != 0:
                return group
        return None

    def noticed(self, condition: Condition, value: str) -> bool:
        """Replaces one condition and runs the tests."""
        text = (ROOT / condition.file).read_text(encoding="utf-8")
        with tempfile.TemporaryDirectory() as name:
            folder = pathlib.Path(name)
            changed = folder / pathlib.Path(condition.file).name
            changed.write_text(text[: condition.start] + VALUES[value] + text[condition.end :], encoding="utf-8")
            objects = dict(self.objects)
            for file in self.users(condition.file):
                objects[file] = folder / (file.replace("/", "_") + ".o")
                self.compile(changed if file == condition.file else ROOT / file, file, objects[file])
            self.link(objects.values(), folder / "tests")
            return self.failing_group(folder / "tests") is not None


def listed() -> list[tuple[str, str, str]]:
    """Rows of the table in the coverage record: file, condition, replacement."""
    text = RECORD.read_text(encoding="utf-8")
    section = text[text.index(SECTION) :].split("\n## ", 1)[0]
    return re.findall(r"^\| `(src/[^`]+)` \| `([^`]+)` \| (true|false) \|", section, re.MULTILINE)


def main() -> int:
    part = sys.argv[1] if len(sys.argv) > 1 else ""
    exceptions = [entry for entry in listed() if part in entry[0]]
    findings = 0

    with tempfile.TemporaryDirectory() as name:
        folder = pathlib.Path(name)
        build = Build(folder)
        for file, output in build.objects.items():
            build.compile(ROOT / file, file, output)
        build.link(build.objects.values(), folder / "tests")
        group = build.failing_group(folder / "tests")
        if group is not None:
            print(f"the tests fail without a replacement: {group}")
            return 2

        files = [file for file in [*build.files, *build.headers()] if file.startswith("src/") and part in file]
        jobs = [(condition, value) for file in files for condition in conditions(file) for value in VALUES]
        with concurrent.futures.ThreadPoolExecutor(os.cpu_count()) as pool:
            results = list(pool.map(lambda job: build.noticed(*job), jobs))

    print(f"{len(jobs)} replacements, {results.count(True)} noticed, {results.count(False)} not noticed")
    for (condition, value), noticed in zip(jobs, results, strict=True):
        entry = (condition.file, condition.code, value)
        if not noticed and entry in exceptions:
            exceptions.remove(entry)
        elif not noticed:
            findings += 1
            print(f"not noticed: {condition.file}:{condition.line}: {condition.code} replaced by {value}")
    for file, code, value in exceptions:
        findings += 1
        print(f"listed in {RECORD.name}, but noticed: {file}: {code} replaced by {value}")
    print(f"{findings} finding(s)")
    return 1 if findings else 0


if __name__ == "__main__":
    sys.exit(main())
