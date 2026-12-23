#!/bin/sh
# Build the nano_j2me BB10/QNX libretro core from the CURRENT source checkout.
# Output goes to out/cores (or OUT_ROOT override); the source tree is never modified.
# Git branch/commit/tag/dirty state is recorded for audit only and never gates the build.
set -eu
HERE=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)
PROJECT_ROOT=$(CDPATH= cd -- "$HERE/../../../.." && pwd)
SRC=${SRC:-$PROJECT_ROOT/projects/java}
OUT_ROOT=${OUT_ROOT:-$PROJECT_ROOT/out}
TOOLCHAIN="$PROJECT_ROOT/projects/nanocoat/toolchain/bb10-qnx.cmake"
ENVSH="$PROJECT_ROOT/tools/build/env/qnx.sh"
[ -f "$ENVSH" ] || { echo "missing $ENVSH" >&2; exit 1; }
[ -f "$TOOLCHAIN" ] || { echo "missing $TOOLCHAIN" >&2; exit 1; }
[ -f "$SRC/CMakeLists.txt" ] || { echo "missing Java source at $SRC (CMakeLists.txt not found)" >&2; exit 1; }
. "$ENVSH"
command -v cmake >/dev/null 2>&1 || { echo "cmake not found" >&2; exit 1; }
command -v ninja >/dev/null 2>&1 || { echo "ninja not found" >&2; exit 1; }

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
OUT_SO="$OUT_ROOT/cores/nano_j2me_libretro_qnx.so"
[ -s "$BUILD/libretro/nano_j2me_libretro.so" ] || { echo "build produced no core library" >&2; exit 1; }
cp -f "$BUILD/libretro/nano_j2me_libretro.so" "$OUT_SO"
if [ -f "$PROJECT_ROOT/tools/build/source-state.py" ] && command -v python3 >/dev/null 2>&1; then
    python3 "$PROJECT_ROOT/tools/build/source-state.py" repo \
        --name java --path "$SRC" --rel-path projects/java --pretty \
        > "$OUT_SO.build-info.json" || true
fi
echo "bb10_version: ${BB10_VERSION:-unknown}"
echo "output: $OUT_SO"
