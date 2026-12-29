#!/usr/bin/env bash
set -euo pipefail
root="$(cd "$(dirname "$0")/.." && pwd)"
core="$root/src/cpp/core"
public="$root/web/sky-carrier/public/replay"
work="$(mktemp -d)"
trap 'rm -f "$work/flight-replay" "$work/sensor-bench.json" "$work/core.js" "$work/core.wasm"; rmdir "$work"' EXIT

# Match scalar reduction order in native and WebAssembly replays.
flags=(-std=c++20 -O2 -Wall -Wextra -fno-exceptions -fno-rtti -ffp-contract=off -DEIGEN_DONT_VECTORIZE
       -I "${EIGEN_INCLUDE_DIR:-/usr/include/eigen3}" -I "$core" -I "$root/include")
sources=("$root/tools/flight_replay.cpp" "$core"/{ocsort_core,inekf_core,guidance_3d_core,vision_uart_parser}.cpp)

if [[ ${1:-} == --wasm ]]; then
    em++ "${flags[@]}" "${sources[@]}" --no-entry -sMALLOC=none -sMODULARIZE=1 -sEXPORT_ES6=1 -sSTACK_SIZE=262144 \
        -sEXPORTED_FUNCTIONS=_replay_run -sEXPORTED_RUNTIME_METHODS=UTF8ToString -o "$work/core.js"
    cp "$work/core.js" "$work/core.wasm" "$public/"
else
    "${CXX:-g++}" "${flags[@]}" "${sources[@]}" -o "$work/flight-replay"
    "$work/flight-replay" > "$work/sensor-bench.json"
    cp "$work/sensor-bench.json" "$public/"
fi
