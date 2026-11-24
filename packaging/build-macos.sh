#!/usr/bin/env bash
# Build dist/BiCAM-<version>-macos.dmg: BiCAM.app in a disk image.
#
# RUN THIS ON A MAC. A Mac program has to be linked against Apple's own
# libraries (AppKit, OpenGL and the rest), which come only with Xcode's
# command line tools and may not be copied to another system. Needs:
#   xcode-select --install
#   Rust (https://rustup.rs)
# Builds for the Mac it is run on (Apple silicon or Intel). NOT YET RUN: this
# script was written on Linux and has never been tried.
set -euo pipefail
cd "$(dirname "$0")/.."
[ "$(uname)" = "Darwin" ] || { echo "this script builds the Mac package and has to be run on a Mac" >&2; exit 1; }

VERSION=$(grep -m1 '^version' Cargo.toml | cut -d'"' -f2)
ARCH=$(uname -m)
OUT="dist/BiCAM-${VERSION}-macos-${ARCH}.dmg"
WORK=$(mktemp -d)
trap 'rm -rf "$WORK"' EXIT

cargo build --release

# ---- the app: a folder macOS shows as one program ----------------------------
APP="$WORK/BiCAM.app"
mkdir -p "$APP/Contents/MacOS" "$APP/Contents/Resources/samples"
install -m 755 target/release/bicam "$APP/Contents/MacOS/bicam"
install -m 644 QUICKSTART.md README.md "$APP/Contents/Resources/"
install -m 644 samples/* "$APP/Contents/Resources/samples/"

# its icon, in every size macOS asks for, made from the 512 px picture
ICONS="$WORK/bicam.iconset"
mkdir -p "$ICONS"
for size in 16 32 128 256 512; do
    sips -z $size $size assets/icon-512.png --out "$ICONS/icon_${size}x${size}.png" >/dev/null
    double=$((size * 2))
    [ $double -le 512 ] && sips -z $double $double assets/icon-512.png --out "$ICONS/icon_${size}x${size}@2x.png" >/dev/null
done
iconutil -c icns "$ICONS" -o "$APP/Contents/Resources/bicam.icns"

cat > "$APP/Contents/Info.plist" <<PLIST
<?xml version="1.0" encoding="UTF-8"?>
<!DOCTYPE plist PUBLIC "-//Apple//DTD PLIST 1.0//EN" "http://www.apple.com/DTDs/PropertyList-1.0.dtd">
<plist version="1.0">
<dict>
    <key>CFBundleName</key><string>BiCAM</string>
    <key>CFBundleDisplayName</key><string>BiCAM</string>
    <key>CFBundleIdentifier</key><string>org.bicam.BiCAM</string>
    <key>CFBundleExecutable</key><string>bicam</string>
    <key>CFBundleIconFile</key><string>bicam</string>
    <key>CFBundlePackageType</key><string>APPL</string>
    <key>CFBundleShortVersionString</key><string>${VERSION}</string>
    <key>CFBundleVersion</key><string>${VERSION}</string>
    <key>LSMinimumSystemVersion</key><string>10.13</string>
    <key>NSHighResolutionCapable</key><true/>
    <key>CFBundleDocumentTypes</key>
    <array>
        <dict>
            <key>CFBundleTypeName</key><string>NC program</string>
            <key>CFBundleTypeRole</key><string>Editor</string>
            <key>CFBundleTypeExtensions</key>
            <array><string>nc</string><string>tap</string><string>gcode</string><string>ngc</string><string>cnc</string><string>bicam</string></array>
        </dict>
    </array>
</dict>
</plist>
PLIST

# ---- the disk image: the app, and a shortcut to Applications to drag it onto ----
STAGE="$WORK/stage"
mkdir -p "$STAGE"
cp -R "$APP" "$STAGE/"
ln -s /Applications "$STAGE/Applications"
mkdir -p dist
rm -f "$OUT"
hdiutil create -volname "BiCAM ${VERSION}" -srcfolder "$STAGE" -ov -format UDZO "$OUT" >/dev/null
echo "built $OUT ($(du -h "$OUT" | cut -f1))"
echo "The app is not signed: the first time, open it with a right-click and Open."
