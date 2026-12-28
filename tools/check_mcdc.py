#!/usr/bin/env python3
# SPDX-License-Identifier: LicenseRef-norxs-RI-1.0
# =====================================================================================
# check_mcdc.py: MC/DC of the modules with unit tests
#
# Usage:  python3 tools/check_mcdc.py [build directory]
#
# Builds the unit tests with GCC 14 and -fcondition-coverage, runs them and reads the result
# of gcov. A decision with several conditions has to be complete: each condition has been shown
# to decide the outcome alone. A decision with one condition has to have been true and false.
# The exceptions are the rows of the table under "Decisions with one outcome" in
# docs/COVERAGE_DEVIATIONS.md.
#
# Exit code 0: complete except for the listed decisions. 1: a decision is incomplete and not
# listed, or a listed decision is complete. 2: the build or a test has failed.
#
# (c) 2026 norxs Technology LLC. All rights reserved.
# =====================================================================================
import json
import pathlib
import re
import subprocess
import sys

ROOT = pathlib.Path(__file__).resolve().parent.parent
RECORD = ROOT / "docs" / "COVERAGE_DEVIATIONS.md"


def run(command, **options):
    """Runs a command. Prints its output and stops the program if it fails."""
    result = subprocess.run([str(part) for part in command], capture_output=True, text=True, **options)
    if result.returncode != 0:
        print(result.stdout[-3000:], result.stderr[-3000:], sep="\n")
        sys.exit(2)
    return result.stdout


def measure(build):
    """Builds and runs the tests. Returns (file, line, conditions, incomplete conditions)."""
    run(["cmake", "-S", ROOT, "-B", build, "-G", "Ninja", "-DNORXS_TARGET=TEST", "-DNORXS_MCDC=ON",
         "-DCMAKE_BUILD_TYPE=Debug", "-DCMAKE_C_COMPILER=gcc-14"])
    run(["cmake", "--build", build, "--clean-first"])
    for old in build.rglob("*.gcda"):
        old.unlink()
    run(["ctest", "--test-dir", build, "--output-on-failure"])

    decisions = []
    for data in sorted(build.rglob("*.c.gcda")):
        report = json.loads(run(["gcov-14", "--json-format", "--conditions", "--stdout", data], cwd=build))
        for entry in report["files"]:
            path = pathlib.Path(entry["file"])
            path = path if path.is_absolute() else pathlib.Path(report["current_working_directory"]) / path
            name = path.resolve().relative_to(ROOT).as_posix() if path.resolve().is_relative_to(ROOT) else ""
            if not name.startswith("src/"):
                continue
            for line in entry["lines"]:
                for decision in line.get("conditions", []):
                    missing = set(decision["not_covered_true"]) | set(decision["not_covered_false"])
                    decisions.append((name, line["line_number"], decision["count"] // 2, len(missing)))
    return decisions


def listed():
    """Decisions of the table in the coverage record: file and source line."""
    text = RECORD.read_text(encoding="utf-8")
    section = text[text.index("## Decisions with one outcome"):].split("\n## ", 1)[0]
    return re.findall(r"^\| `(src/[^`]+)` \| `([^`]+)` \|", section, re.MULTILINE)


def main():
    build = pathlib.Path(sys.argv[1] if len(sys.argv) > 1 else ROOT / "build" / "mcdc").resolve()
    decisions = measure(build)
    sources = {name: (ROOT / name).read_text(encoding="utf-8").splitlines() for name, *_ in decisions}
    exceptions = listed()
    findings = 0

    print(f"{'file':60}{'several conditions':>20}{'one condition':>16}")
    totals = [0, 0, 0, 0]
    for name in sorted(sources):
        several = [(count, missing) for file, _, count, missing in decisions if file == name and count > 1]
        single = [missing for file, _, count, missing in decisions if file == name and count == 1]
        row = [sum(c - m for c, m in several), sum(c for c, _ in several), single.count(0), len(single)]
        totals = [a + b for a, b in zip(totals, row)]
        print(f"{name:60}{f'{row[0]}/{row[1]}':>20}{f'{row[2]}/{row[3]}':>16}")
    print(f"{'total':60}{f'{totals[0]}/{totals[1]}':>20}{f'{totals[2]}/{totals[3]}':>16}")

    for name, line, count, missing in decisions:
        if missing > 0:
            code = " ".join(sources[name][line - 1].split())
            if (count == 1) and ((name, code) in exceptions):
                exceptions.remove((name, code))
            else:
                findings += 1
                print(f"incomplete: {name}:{line}: {missing} of {count} condition(s): {code}")
    for name, code in exceptions:
        findings += 1
        print(f"listed in {RECORD.name}, but complete: {name}: {code}")
    print(f"{findings} finding(s)")
    return 1 if findings else 0


if __name__ == "__main__":
    sys.exit(main())
