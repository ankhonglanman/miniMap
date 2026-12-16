#!/usr/bin/env bash
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
SO_FILE="$ROOT_DIR/rust/target/release/libnav_ffi.so"

if [[ ! -f "$SO_FILE" ]] || find "$ROOT_DIR/rust/crates/nav-core/src" "$ROOT_DIR/rust/crates/nav-ffi/src" -type f -newer "$SO_FILE" | grep -q .; then
  echo "Đang biên dịch thư viện định tuyến..."
  cd "$ROOT_DIR/rust"
  cargo build --release -p nav-ffi
  cd "$ROOT_DIR"
fi

echo "Đang mở Hệ thống Định tuyến & Mô phỏng Thuật toán Đồ thị..."
exec /usr/bin/python3 "$ROOT_DIR/desktop/linux/app.py" "$@"
