#!/usr/bin/env bash
set -eo pipefail
src=$(cd "$(dirname "$0")" && pwd)
if ! command -v idf.py >/dev/null; then
    source "${IDF_PATH:-$HOME/esp/esp-idf}/export.sh" >/dev/null
fi
bash "$src/build.sh"
exec python "$src/board_lab.py" "$@"
