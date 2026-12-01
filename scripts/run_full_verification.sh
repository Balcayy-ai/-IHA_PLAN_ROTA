#!/usr/bin/env bash
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT_DIR"

echo "==> [1/4] Release build + CTest"
cmake --preset release
cmake --build --preset release
ctest --preset release --output-on-failure

echo "==> [2/4] Debug build + CTest"
cmake --preset debug
cmake --build --preset debug
ctest --preset debug --output-on-failure

echo "==> [3/4] UBSan + -Werror build + CTest"
cmake -S . -B build/ubsan -G Ninja \
  -DCMAKE_BUILD_TYPE=Debug \
  -DUAV_PLANNER_WARNINGS_AS_ERRORS=ON \
  -DCMAKE_CXX_FLAGS="-fsanitize=undefined -fno-omit-frame-pointer" \
  -DCMAKE_EXE_LINKER_FLAGS="-fsanitize=undefined"
cmake --build build/ubsan
ctest --test-dir build/ubsan --output-on-failure

echo "==> [4/4] Smoke testing all scenarios & procedural generator"
CLI="./build/release/uav_planner_cli"
for sc in scenarios/*.scenario; do
  echo "  Testing scenario: $sc"
  "$CLI" --scenario "$sc" --smooth --no-color > /dev/null
done

TMP_SCENARIO="$(mktemp /tmp/uav_proc_XXXXXX.scenario)"
trap 'rm -f "$TMP_SCENARIO"' EXIT
python3 scripts/generate_realistic_scenarios.py --seed 101 --output "$TMP_SCENARIO"
"$CLI" --scenario "$TMP_SCENARIO" --smooth --no-color > /dev/null

echo "ALL VERIFICATION GATES PASSED."
