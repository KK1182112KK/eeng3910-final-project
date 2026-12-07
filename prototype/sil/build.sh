#!/bin/sh
# Build the SIL bench against a firmware tree.
#   ./build.sh [CORE_DIR] [OUT] [legacy]
# CORE_DIR defaults to ../Multi_Channel_Smart_Energy_Monitor/Core.
# "legacy" builds the original single-file main.c (v1.0, commit 3d7f32d).
set -e
cd "$(dirname "$0")"
CORE=${1:-../Multi_Channel_Smart_Energy_Monitor/Core}
OUT=${2:-proto_sil}
CFLAGS="-std=gnu99 -O2 -Wall -Wno-unused-variable -Wno-unused-function -Istubs -I$CORE/Inc"
DEF=""
[ "$3" = legacy ] && DEF="-DSIL_LEGACY"

# Application sources only; CubeMX peripheral init and HAL are replaced by stubs.
APP=""
for f in "$CORE"/Src/*.c; do
    case "$(basename "$f")" in
        main.c|adc.c|gpio.c|tim.c|usart.c|stm32l4xx_*|system_stm32l4xx.c|syscalls.c|sysmem.c) ;;
        *) APP="$APP $f" ;;
    esac
done

OBJ=$(mktemp -d)
for f in $APP; do
    gcc $CFLAGS -c "$f" -o "$OBJ/$(basename "$f" .c).o"
done
gcc $CFLAGS -Wno-return-type -include sil_hooks.h -c "$CORE/Src/main.c" -o "$OBJ/main.o"
gcc $CFLAGS $DEF -c proto_sil.c -o "$OBJ/bench.o"
gcc "$OBJ"/*.o -lm -o "$OUT"
rm -rf "$OBJ"
