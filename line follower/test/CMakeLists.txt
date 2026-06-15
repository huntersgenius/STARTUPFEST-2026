# ════════════════════════════════════════════════════════════════════════════
# CMakeLists.txt — Host-side property-test target for esp32-line-follower
# ════════════════════════════════════════════════════════════════════════════
#
# Builds a native test runner (main_test.cpp) that exercises the mirrored pure
# logic in logic_core.hpp and links RapidCheck for property-based testing.
#
# RapidCheck is fetched automatically via FetchContent, so NO manual install is
# required (an internet connection is needed on the first configure to clone it).
#
# Usage:
#   cmake -S . -B build
#   cmake --build build
#   ctest --test-dir build --output-on-failure      # or run ./build/lf_tests
#
# See README.md for the g++ fallback that does not use CMake.
# ════════════════════════════════════════════════════════════════════════════

cmake_minimum_required(VERSION 3.14)
project(esp32_line_follower_tests CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

include(FetchContent)

# ── RapidCheck: C++ property-based testing library ──
FetchContent_Declare(
    rapidcheck
    GIT_REPOSITORY https://github.com/emil-e/rapidcheck.git
    GIT_TAG        ff6af6fc683159deb51c543b065eba14dfcf329b  # pinned for reproducibility
)
FetchContent_MakeAvailable(rapidcheck)

add_executable(lf_tests main_test.cpp)
target_include_directories(lf_tests PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(lf_tests PRIVATE rapidcheck)
target_compile_definitions(lf_tests PRIVATE LF_HAVE_RAPIDCHECK=1)

enable_testing()
add_test(NAME lf_tests COMMAND lf_tests)
