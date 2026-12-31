#!/bin/bash
# Cross-compile static aarch64-musl C++ server + tests + package web frontend.
set -euo pipefail

ROOT_DIR=$(cd "$(dirname "$0")/.." && pwd)
WS_DIR=$(cd "$ROOT_DIR/.." && pwd)
ZIG="${ZIG:-$ROOT_DIR/tools/toolchains/zig-macos-aarch64-0.14.0/zig}"
BUILD_DIR="$ROOT_DIR/build-pi"
DIST_DIR="$BUILD_DIR/package"

if [ ! -x "$ZIG" ]; then
  echo "Zig toolchain not found at $ZIG" >&2
  exit 1
fi

# Build React frontend if needed (or refresh with BUILD_WEB=1).
if [ "${BUILD_WEB:-0}" = "1" ] || [ ! -f "$WS_DIR/app/dist/index.html" ]; then
  (cd "$WS_DIR/app" && npm run build)
fi

mkdir -p "$BUILD_DIR" "$DIST_DIR/tests" "$DIST_DIR/www"

CXXFLAGS=(
  -target aarch64-linux-musl
  -std=c++20
  -O2
  -s
  -static
  -pthread
  -I"$ROOT_DIR/include"
  -I"$ROOT_DIR/generated"
  -I"$ROOT_DIR/third_party"
)

CORE_SRC=(
  "$ROOT_DIR/src/serial_port_posix.cpp"
  "$ROOT_DIR/src/feetech_bus.cpp"
  "$ROOT_DIR/src/kinematics.cpp"
  "$ROOT_DIR/src/calibration.cpp"
  "$ROOT_DIR/src/controller.cpp"
)

echo "[build_pi] compiling lekiwi-server (aarch64-linux-musl static)..."
"$ZIG" c++ "${CXXFLAGS[@]}" \
  "${CORE_SRC[@]}" \
  "$ROOT_DIR/src/http_server.cpp" \
  "$ROOT_DIR/src/main.cpp" \
  -o "$BUILD_DIR/lekiwi-server"

echo "[build_pi] compiling board-side unit tests..."
"$ZIG" c++ "${CXXFLAGS[@]}" \
  "${CORE_SRC[@]}" \
  "$ROOT_DIR/tests/test_feetech_frames.cpp" \
  -o "$BUILD_DIR/test_feetech_frames"

"$ZIG" c++ "${CXXFLAGS[@]}" \
  -DGOLDEN_JSON_PATH='"/opt/lekiwi/tests/ik_golden.json"' \
  "${CORE_SRC[@]}" \
  "$ROOT_DIR/tests/test_kinematics_parity.cpp" \
  -o "$BUILD_DIR/test_kinematics_parity"

"$ZIG" c++ "${CXXFLAGS[@]}" \
  -DTEST_TMP_DIR='"/tmp/lekiwi_mock_tests"' \
  "${CORE_SRC[@]}" \
  "$ROOT_DIR/tests/test_controller_mock.cpp" \
  -o "$BUILD_DIR/test_controller_mock"


"$ZIG" c++ "${CXXFLAGS[@]}" \
  "${CORE_SRC[@]}" \
  "$ROOT_DIR/tests/test_serial_pty.cpp" -lutil \
  -o "$BUILD_DIR/test_serial_pty"

echo "[build_pi] packaging..."
cp "$BUILD_DIR/lekiwi-server" "$DIST_DIR/lekiwi-server"
cp "$BUILD_DIR/test_feetech_frames" "$BUILD_DIR/test_kinematics_parity" "$BUILD_DIR/test_controller_mock" "$BUILD_DIR/test_serial_pty" "$DIST_DIR/tests/"
cp "$ROOT_DIR/tests/data/ik_golden.json" "$DIST_DIR/tests/"
rm -rf "$DIST_DIR/www"
cp -R "$WS_DIR/app/dist" "$DIST_DIR/www"
cp "$ROOT_DIR/deploy/99-lekiwi.rules" "$DIST_DIR/"
cp "$ROOT_DIR/deploy/lekiwi.service" "$DIST_DIR/"
cp "$ROOT_DIR/deploy/install.sh" "$DIST_DIR/install.sh"
chmod 755 "$DIST_DIR/install.sh" "$DIST_DIR/lekiwi-server"

cd "$BUILD_DIR"
tar czf "$BUILD_DIR/lekiwi-pi-aarch64.tar.gz" -C "$DIST_DIR" .
echo "[build_pi] package ready: $BUILD_DIR/lekiwi-pi-aarch64.tar.gz"
ls -lh "$BUILD_DIR/lekiwi-server" "$BUILD_DIR/lekiwi-pi-aarch64.tar.gz"
file "$BUILD_DIR/lekiwi-server" || true
