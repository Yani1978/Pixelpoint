#!/bin/sh
# Runs the public jsmolka/gba-tests ROMs (MIT licensed) headless through Pixelpoint.
# Usage: tests/run_gba_tests.sh   (needs git, a C++ compiler and internet)
set -e
cd "$(dirname "$0")/.."
[ -d /tmp/gba-tests ] || git clone --depth 1 https://github.com/jsmolka/gba-tests /tmp/gba-tests
g++ -std=c++17 -O2 -Iapp/src/main/cpp/core app/src/main/cpp/core/*.cpp tools/romtest.cpp -o /tmp/romtest
for r in arm thumb memory unsafe bios; do /tmp/romtest /tmp/gba-tests/$r/$r.gba 400 || true; done
echo "r12=0 means every test in that ROM passed; otherwise r12 is the first failing test number."
