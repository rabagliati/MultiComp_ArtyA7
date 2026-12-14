#!/bin/bash -x

set -euo pipefail

BASE_HEX="SCMonitor-v100-R1-RC2014-08k-ROM.hex"
PATCH_HEX="../../CPM-sd-image/build/cpmboot.hex"
OUT_HEX="SCMonitor-cpmboot.hex"
OUT_MEM="SCMonitor-cpmboot.mem"

[[ -f "$BASE_HEX" ]]  || { echo "Error: missing $BASE_HEX" >&2; exit 1; }
[[ -f "$PATCH_HEX" ]] || { echo "Error: missing $PATCH_HEX" >&2; exit 1; }

{
  grep -vE '^\s*:[0-9A-Fa-f]{6}01' "$BASE_HEX"
  grep -vE '^\s*:[0-9A-Fa-f]{6}01' "$PATCH_HEX"
  printf ':00000001FF\n'
} | tr -d '\r' > "$OUT_HEX"

echo "Wrote $OUT_HEX"

./convert.py $OUT_HEX $OUT_MEM

