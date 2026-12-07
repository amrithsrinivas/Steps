#!/usr/bin/env bash
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT_DIR"

OUT_DIR="${1:-$ROOT_DIR/dist}"

echo "[1/3] Checking wasm32 WebGPU compilation..."
cargo clippy --target wasm32-unknown-unknown -- -D warnings

echo "[2/3] Building Trunk WebGPU bundle into $OUT_DIR..."
trunk build --release --dist "$OUT_DIR"

echo "[3/3] Web bundle ready:"
ls -lh "$OUT_DIR"
