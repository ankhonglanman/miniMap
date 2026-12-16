#!/usr/bin/env bash
set -euo pipefail

if [[ "$(uname -s)" != "Darwin" ]]; then
  echo "Lưu ý: Script build_ios_rust.sh cần chạy trên macOS có Xcode (hoặc GitHub Actions runner macos-latest)."
  exit 1
fi

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
RUST_DIR="$ROOT_DIR/rust"
OUT_DIR="$ROOT_DIR/mobile/ios/Frameworks"
HEADER_DIR="$RUST_DIR/crates/nav-ffi/include"

mkdir -p "$OUT_DIR"
cd "$RUST_DIR"

rustup target add aarch64-apple-ios aarch64-apple-ios-sim x86_64-apple-ios

cargo build --profile mobile -p nav-ffi --target aarch64-apple-ios
cargo build --profile mobile -p nav-ffi --target aarch64-apple-ios-sim
cargo build --profile mobile -p nav-ffi --target x86_64-apple-ios

SIM_FAT_DIR="$RUST_DIR/target/ios-sim-fat"
mkdir -p "$SIM_FAT_DIR"
lipo -create \
  "$RUST_DIR/target/aarch64-apple-ios-sim/mobile/libnav_ffi.a" \
  "$RUST_DIR/target/x86_64-apple-ios/mobile/libnav_ffi.a" \
  -output "$SIM_FAT_DIR/libnav_ffi.a"

rm -rf "$OUT_DIR/NavCore.xcframework"
xcodebuild -create-xcframework \
  -library "$RUST_DIR/target/aarch64-apple-ios/mobile/libnav_ffi.a" -headers "$HEADER_DIR" \
  -library "$SIM_FAT_DIR/libnav_ffi.a" -headers "$HEADER_DIR" \
  -output "$OUT_DIR/NavCore.xcframework"

echo "Đã tạo XCFramework iOS tại: $OUT_DIR/NavCore.xcframework"
