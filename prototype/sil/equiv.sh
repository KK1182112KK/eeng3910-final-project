#!/bin/sh
# Prove that two firmware versions behave the same on the SIL bench.
# Both run every scenario with SIL_TRACE=1, which records each output-pin
# change, each UART transmission (byte for byte, with its time) and a hash of
# every pin write. Identical traces = identical observable behaviour in
# these scenarios.
#   ./equiv.sh [GIT_REF]     default: 3d7f32d = v1.0, the original main.c
set -e
cd "$(dirname "$0")"
REF=${1:-3d7f32d}
TMP=$(mktemp -d)
git -C .. archive "$REF" Multi_Channel_Smart_Energy_Monitor/Core | tar -x -C "$TMP"
LEGACY=""
[ -f "$TMP/Multi_Channel_Smart_Energy_Monitor/Core/Inc/loads.h" ] || LEGACY=legacy
./build.sh "$TMP/Multi_Channel_Smart_Energy_Monitor/Core" "$TMP/sil_ref" $LEGACY 2>/dev/null
./build.sh ../Multi_Channel_Smart_Energy_Monitor/Core "$TMP/sil_new" 2>/dev/null
SIL_TRACE=1 "$TMP/sil_ref" 300 > "$TMP/ref.txt"
SIL_TRACE=1 "$TMP/sil_new" 300 > "$TMP/new.txt"
echo "$REF: $(grep -c '^T' "$TMP/ref.txt") trace lines, $(grep -c '^H' "$TMP/ref.txt") scenario runs"
if cmp -s "$TMP/ref.txt" "$TMP/new.txt"; then
    echo "IDENTICAL: every pin change, UART byte and pin-write hash matches."
    rm -rf "$TMP"
else
    echo "DIFFERENT: first differences below (full traces in $TMP)"
    diff "$TMP/ref.txt" "$TMP/new.txt" | head -20
    exit 1
fi
