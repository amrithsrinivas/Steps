#!/usr/bin/env bash
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT_DIR"

echo "[1/4] Building release binary..."
cargo build --release

APP_BUNDLE="${1:-$ROOT_DIR/Steps.app}"
CONTENTS_DIR="$APP_BUNDLE/Contents"
MACOS_DIR="$CONTENTS_DIR/MacOS"
RESOURCES_DIR="$CONTENTS_DIR/Resources"

echo "[2/4] Assembling $APP_BUNDLE..."
rm -rf "$APP_BUNDLE"
mkdir -p "$MACOS_DIR" "$RESOURCES_DIR"

cp "$ROOT_DIR/target/release/steps" "$MACOS_DIR/steps"
chmod +x "$MACOS_DIR/steps"
cp "$ROOT_DIR/assets/macos/Info.plist" "$CONTENTS_DIR/Info.plist"
cp "$ROOT_DIR/assets/macos/AppIcon.icns" "$RESOURCES_DIR/AppIcon.icns"

echo "[3/4] Applying ad-hoc signature..."
codesign --force --deep --sign - "$APP_BUNDLE"

echo "[4/4] Verifying bundle..."
plutil -lint "$CONTENTS_DIR/Info.plist"
codesign --verify --strict "$APP_BUNDLE"
echo "Done: $APP_BUNDLE"
