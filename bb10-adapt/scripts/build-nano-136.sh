#!/bin/sh
# Build the nano_j2me BB10/QNX libretro core from the verified M11 source tree.
# Output goes to out/cores (or BUILD_ROOT override); the source tree is never modified.
set -eu
HERE=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)
PROJECT_ROOT=$(CDPATH= cd -- "$HERE/../../../.." && pwd)
SRC=${SRC:-$PROJECT_ROOT/projects/java}
OUT_ROOT=${OUT_ROOT:-$PROJECT_ROOT/out}
VERIFIED_COMMIT=308dc496ddfda5f1d2504b807ab922289d5aa47a
TOOLCHAIN="$PROJECT_ROOT/projects/nanocoat/toolchain/bb10-qnx.cmake"
ENVSH="$PROJECT_ROOT/tools/build/env/qnx.sh"
[ -f "$ENVSH" ] || { echo "missing $ENVSH" >&2; exit 1; }
[ -f "$TOOLCHAIN" ] || { echo "missing $TOOLCHAIN" >&2; exit 1; }
. "$ENVSH"
# Guard: production sources must match the M11-verified commit; only bb10-adapt may be added.
if ! git -C "$SRC" merge-base --is-ancestor "$VERIFIED_COMMIT" HEAD; then
    echo "error: $SRC HEAD is not the verified M11 source (308dc496...)" >&2; exit 1
fi
if [ -n "$(git -C "$SRC" diff --name-only "$VERIFIED_COMMIT" HEAD -- . ':(exclude)bb10-adapt')" ]; then
    echo "error: $SRC production files differ from verified M11 commit" >&2; exit 1
fi
if [ -n "$(git -C "$SRC" status --porcelain)" ]; then
    echo "error: $SRC working tree is dirty" >&2; exit 1
fi
TS=$(date +%Y%m%d-%H%M%S)-$$
BUILD="$OUT_ROOT/tmp/nano-letterbox-$TS"
mkdir -p "$BUILD" "$OUT_ROOT/cores"
cmake -S "$SRC" -B "$BUILD" -G Ninja \
    -DCMAKE_TOOLCHAIN_FILE="$TOOLCHAIN" \
    -DCMAKE_BUILD_TYPE=Release \
    -DNJ_BUILD_TESTS=OFF \
    -DNJ_BUILD_SDL2=OFF \
    -DNJ_BUILD_CLI=OFF \
    -DNJ_BUILD_LIBRETRO=ON \
    -DNJ_LIBRETRO_NO_SHUTDOWN=OFF \
    -DNJ_BUILD_POSIX_NETWORK=OFF \
    -DNJ_BUILD_WEB=OFF \
    -DNJ_BUILD_EMBEDDED_PORTS=OFF \
    -DNJ_LIBRETRO_LETTERBOX=enabled
cmake --build "$BUILD" --target nano_j2me_libretro --parallel "${JOBS:-$(nproc)}"
cp -f "$BUILD/libretro/nano_j2me_libretro.so" "$OUT_ROOT/cores/nano_j2me_libretro_qnx.so"
echo "output: $OUT_ROOT/cores/nano_j2me_libretro_qnx.so"
