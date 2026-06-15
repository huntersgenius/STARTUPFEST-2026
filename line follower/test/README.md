# Host-side property tests — esp32-line-follower

This directory holds the **host-side C++ property-test target** for the
`line_follower.ino` firmware. It is **not part of the firmware build** — it
exists only so the firmware's pure logic can be exercised on a development
machine with [RapidCheck](https://github.com/emil-e/rapidcheck).

## ⚠️ logic_core.hpp mirrors the .ino — keep it in sync

The deliverable is a single `line_follower.ino`. To make its pure logic testable
on a host, that logic is **mirrored** into [`logic_core.hpp`](./logic_core.hpp),
which has **no Arduino / hardware dependencies**.

`logic_core.hpp` must be kept behavior-equivalent to the corresponding pure
functions in `line_follower.ino`. **Whenever a pure function changes in the
`.ino`, mirror the change into `logic_core.hpp`** or the property tests will no
longer reflect the firmware.

The pure logic covered here:

| `.ino` pure function | Mirrored in `logic_core.hpp` | Added by task |
| --- | --- | --- |
| `Config` defaults, `validateField`, `applyConfigUpdate` | yes | 2.1 |
| `mapSensors` (sensor detection / polarity) | yes | 3.1 |
| `computePID` (error, correction, clamping, lost-line) | yes | 4.1 |
| `clampDuty` (PWM clamp) | yes | 6.1 |
| `configToKV` / `kvToConfig` (NVS round-trip) | yes | 7.1 |
| `buildTelemetryJson` (telemetry serialization) | yes | 8.1 |

## Files

- `logic_core.hpp` — mirrored pure structs + logic (scaffold; bodies filled by later tasks)
- `main_test.cpp` — RapidCheck test runner (Properties 1–16 added by later tasks)
- `CMakeLists.txt` — preferred build; fetches RapidCheck automatically
- `build_gpp.sh` — g++ fallback build (no CMake)

## Build & run (preferred: CMake + FetchContent)

CMake fetches and builds RapidCheck for you (no manual install needed; requires
network access on first configure):

```sh
cmake -S . -B build
cmake --build build
ctest --test-dir build --output-on-failure
# or run the binary directly:
./build/lf_tests
```

## Build & run (fallback: g++)

`g++` cannot fetch RapidCheck itself, so clone and build it once:

```sh
git clone https://github.com/emil-e/rapidcheck.git
cmake -S rapidcheck -B rapidcheck/build && cmake --build rapidcheck/build

# then build the tests against it:
RAPIDCHECK_DIR=./rapidcheck ./build_gpp.sh
./lf_tests
```

Without `RAPIDCHECK_DIR`, `build_gpp.sh` does a **scaffold-only** compile that
just verifies `logic_core.hpp` + `main_test.cpp` are valid C++ (no properties).

On Windows without `bash`, use the CMake path above, or compile the scaffold
directly, e.g.:

```powershell
g++ -std=c++17 -I. main_test.cpp -o lf_tests.exe
```

## Properties

Each of the 16 correctness properties from `design.md` is implemented as a
**single** property-based test running **100+ iterations**, tagged with a
comment referencing its design property number, e.g.:

```cpp
// Feature: esp32-line-follower, Property 7: Differential PWM formula and clamping
```

These are added incrementally by the tasks listed in the table above.
