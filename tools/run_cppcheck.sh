#!/usr/bin/env bash
# SPDX-License-Identifier: LicenseRef-norxs-RI-1.0
# (c) 2026 norxs Technology LLC. All rights reserved.
#
# Static analysis with cppcheck and its MISRA rules. The exit code is 1 for every finding that is
# not recorded as a deviation in cppcheck_suppressions.txt.
# Usage: tools/run_cppcheck.sh
set -euo pipefail
cd "$(dirname "$0")/.."

# Every folder with a header is an include folder
include=()
while IFS= read -r folder; do
  include+=(-I "$folder")
done < <(find include src -name '*.h' -exec dirname {} \; | sort -u)

# With -D cppcheck looks at one configuration: the one for the device, without the code for the
# unit tests
options=(--enable=all --addon=misra --library=posix -D CLOCK_MONOTONIC=1 -U UNIT_TEST_BUILD --std=c11
         --inline-suppr --quiet --error-exitcode=1 --suppressions-list=tools/cppcheck_suppressions.txt
         --suppress=checkersReport "${include[@]}")

# All sources with the data sizes of the Cortex-M7
cppcheck "${options[@]}" --platform=unix32-unsigned src/m7_rtos/ src/qnx_a53/

# The firewall again with the data sizes of the Cortex-A53. It does not use everything in the
# shared headers, so the rules on unused types, tags and macros are for the run above
cppcheck "${options[@]}" --platform=unix64-unsigned \
  --suppress=misra-c2012-2.3 --suppress=misra-c2012-2.4 --suppress=misra-c2012-2.5 src/qnx_a53/
echo "cppcheck: no finding"
