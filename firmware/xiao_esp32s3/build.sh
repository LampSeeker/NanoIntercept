#!/usr/bin/env bash
set -eo pipefail
src=$(cd "$(dirname "$0")" && pwd)
if ! command -v idf.py >/dev/null; then
    source "${IDF_PATH:-$HOME/esp/esp-idf}/export.sh" >/dev/null
fi
# ESP-IDF does not support spaces in the source path. Keep generated files in WSL.
key=$(printf '%s' "$src" | sha256sum | cut -c1-12)
work="$HOME/.cache/test-guidance/xiao-$key"
out="$src/build"
mkdir -p "$work/main/core" "$work/main/include" "$out"
cp -r "$src/../../include/aerokit" "$work/main/include/"
cd "$work"
for f in CMakeLists.txt sdkconfig.defaults main/CMakeLists.txt main/main.cpp main/precision.hpp; do
    cmp -s "$src/$f" "$f" || cp "$src/$f" "$f"
done
for f in "$src"/../../src/cpp/core/*.hpp "$src"/../../src/cpp/core/*.cpp; do
    dst="$work/main/core/$(basename "$f")"
    cmp -s "$f" "$dst" || cp "$f" "$dst"
done
config=$(sha256sum sdkconfig.defaults | cut -c1-12)
idf.py -DIDF_TARGET=esp32s3 -DSDKCONFIG="$work/sdkconfig.$config" build
cd build
python -m esp_idf_size --format json xiao_selftest.map > "$out/size.json"
python -m esp_idf_size xiao_selftest.map > "$out/size.txt"
python -m esptool --chip esp32s3 merge_bin -o selftest-flash.bin --fill-flash-size 8MB @flash_args
cp xiao_selftest.bin xiao_selftest.elf selftest-flash.bin "$out/"
cat "$out/size.txt"
if [[ ${1:-} == --test ]]; then
    python "$src/smoke.py" "$out/qemu.log"
    c++ -std=c++20 -O2 -ffp-contract=off "$src/precision_host.cpp" -o "$work/precision_host"
    "$work/precision_host" > "$out/precision-host.log"
    python "$src/precision_report.py" "$out"
fi
