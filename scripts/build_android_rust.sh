#!/usr/bin/env bash
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
RUST_DIR="$ROOT_DIR/rust"
ANDROID_APP="$ROOT_DIR/mobile/android/app/src/main"
JNI_DIR="$ANDROID_APP/jniLibs"
ASSETS_DIR="$ANDROID_APP/assets"

export ANDROID_HOME="${ANDROID_HOME:-$HOME/Android/Sdk}"
NDK_DIR="$(ls -d "$ANDROID_HOME"/ndk/* 2>/dev/null | sort -V | tail -n 1 || true)"
if [[ -z "$NDK_DIR" ]]; then
  echo "Không tìm thấy Android NDK trong $ANDROID_HOME/ndk"
  exit 1
fi

TOOLCHAIN_BIN="$NDK_DIR/toolchains/llvm/prebuilt/linux-x86_64/bin"
export CARGO_TARGET_X86_64_LINUX_ANDROID_LINKER="$TOOLCHAIN_BIN/x86_64-linux-android24-clang"
export CARGO_TARGET_AARCH64_LINUX_ANDROID_LINKER="$TOOLCHAIN_BIN/aarch64-linux-android24-clang"

mkdir -p "$JNI_DIR/x86_64" "$JNI_DIR/arm64-v8a" "$ASSETS_DIR"

cd "$RUST_DIR"
cargo build --profile mobile -p nav-android-jni --target x86_64-linux-android
cargo build --profile mobile -p nav-android-jni --target aarch64-linux-android

cp "$RUST_DIR/target/x86_64-linux-android/mobile/libnav_android.so" "$JNI_DIR/x86_64/libnav_android.so"
cp "$RUST_DIR/target/aarch64-linux-android/mobile/libnav_android.so" "$JNI_DIR/arm64-v8a/libnav_android.so"
cp "$ROOT_DIR/data/compiled/lang_dai_hoc_roads.navbin" "$ASSETS_DIR/lang_dai_hoc_roads.navbin"

echo "Đã biên dịch thư viện JNI Rust cho Android:"
ls -lh "$JNI_DIR"/x86_64/libnav_android.so "$JNI_DIR"/arm64-v8a/libnav_android.so "$ASSETS_DIR/lang_dai_hoc_roads.navbin"
