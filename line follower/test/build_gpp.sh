#!/usr/bin/env bash
# ════════════════════════════════════════════════════════════════════════════
# build_gpp.sh — g++ fallback build for the esp32-line-follower host tests
# ════════════════════════════════════════════════════════════════════════════
#
# Use this when you prefer a plain g++ build over CMake. It expects RapidCheck
# to be available locally (clone + build once), since g++ alone cannot fetch it.
#
#   git clone https://github.com/emil-e/rapidcheck.git
#   cmake -S rapidcheck -B rapidcheck/build && cmake --build rapidcheck/build
#
# Then point RAPIDCHECK_DIR at the clone and run this script:
#
#   RAPIDCHECK_DIR=./rapidcheck ./build_gpp.sh
#   ./lf_tests
#
# If RAPIDCHECK_DIR is unset, the script does a scaffold-only compile that just
# verifies logic_core.hpp + main_test.cpp are valid C++ (no properties run).
# ════════════════════════════════════════════════════════════════════════════
set -euo pipefail
cd "$(dirname "$0")"

if [[ -n "${RAPIDCHECK_DIR:-}" ]]; then
    echo "Building with RapidCheck from: ${RAPIDCHECK_DIR}"
    g++ -std=c++17 -Wall -Wextra \
        -DLF_HAVE_RAPIDCHECK=1 \
        -I. -I"${RAPIDCHECK_DIR}/include" \
        main_test.cpp \
        -L"${RAPIDCHECK_DIR}/build" -lrapidcheck \
        -o lf_tests
    echo "Built ./lf_tests (with RapidCheck)."
else
    echo "RAPIDCHECK_DIR not set — scaffold-only compile (no properties)."
    g++ -std=c++17 -Wall -Wextra -I. main_test.cpp -o lf_tests
    echo "Built ./lf_tests (scaffold only)."
fi
