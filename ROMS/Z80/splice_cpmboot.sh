#!/bin/bash -x

BASE_HEX="SCMonitor-v100-R1-RC2014-08k-ROM.hex"
PATCH_HEX="../../CPM-sd-image/build/cpmboot.hex"
OUT_MEM="SCMonitor-cpmboot.mem"

[[ -f "$BASE_HEX" ]]  || { echo "Error: missing $BASE_HEX" >&2; exit 1; }
[[ -f "$PATCH_HEX" ]] || { echo "Error: missing $PATCH_HEX" >&2; exit 1; }

# patch command ("CPM" replacing "ROM" command) and jump address 0x1F00
srec_cat $BASE_HEX -intel \
         $PATCH_HEX -intel \
         - -hex_dump --contradictory-bytes=ignore -redundant-bytes=ignore \
         -o $OUT_MEM -vmem 8 <<PATCH
1359: C3 50 4D
1385: 00 1F
PATCH

touch Z80_CPM_BASIC_ROM.sv
