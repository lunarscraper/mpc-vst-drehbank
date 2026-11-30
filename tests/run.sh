#!/usr/bin/env bash
# Offline test of the Drehbank (x86, ASan/UBSan) against Akai's SDK framework, then a CPU benchmark (-O2).
#   SDK=<path to mpc-plugin-builder-sdk> bash tests/run.sh
# Default SDK path: ../mpc-plugin-builder-sdk next to this repo. Needs g++ (C++17). Prints PASSED/FAILED.
# The plugin is built with -DDREHBANK_TEST (exports drehbank_test_control(), which feeds Control In; no ALSA needed).
set -euo pipefail
cd "$(dirname "$0")/.."
SDK="${SDK:-../mpc-plugin-builder-sdk}"
[ -f "$SDK/framework/mpc_plugin.h" ] || { echo "SDK framework not found at $SDK (set SDK=...)"; exit 1; }
SRC=plugins/Drehbank/src
OUT=tests/build
mkdir -p "$OUT"
SAN="-fsanitize=address,undefined -fno-sanitize-recover=undefined"
g++ -O0 -g $SAN -std=c++17 -fPIC -shared -Wall -Wextra -DDREHBANK_TEST -I"$SDK/framework" -I"$SRC" \
    -o "$OUT/drehbank-asan.so" "$SRC"/*.cpp -ldl -lpthread
g++ -O0 -g $SAN -std=c++17 -o "$OUT/host_test" tests/host_test.cpp -ldl
ASAN_OPTIONS=detect_leaks=0 "$OUT/host_test" "$OUT/drehbank-asan.so"
g++ -O2 -std=c++17 -fPIC -shared -fvisibility=hidden -DDREHBANK_TEST -I"$SDK/framework" -I"$SRC" \
    -o "$OUT/drehbank-o2.so" "$SRC"/*.cpp -ldl -lpthread
g++ -O2 -std=c++17 -o "$OUT/bench" tests/host_test.cpp -ldl
"$OUT/bench" "$OUT/drehbank-o2.so" bench
