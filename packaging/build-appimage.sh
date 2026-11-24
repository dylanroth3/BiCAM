#!/usr/bin/env bash
# Build dist/BiCAM-<version>-x86_64.AppImage.
#
# Needs: cargo, mksquashfs (squashfs-tools), python3, and one existing
# type-2 AppImage to take the standard AppImage runtime from. Pass that
# AppImage as the first argument, or set APPIMAGE_RUNTIME to a runtime file.
set -euo pipefail
cd "$(dirname "$0")/.."

VERSION=$(grep -m1 '^version' Cargo.toml | cut -d'"' -f2)
OUT="dist/BiCAM-${VERSION}-x86_64.AppImage"
WORK=$(mktemp -d)
trap 'rm -rf "$WORK"' EXIT

cargo build --release

# ---- the AppDir: what is inside the AppImage -------------------------------
APPDIR="$WORK/BiCAM.AppDir"
mkdir -p "$APPDIR/usr/bin" "$APPDIR/usr/share/applications" \
         "$APPDIR/usr/share/icons/hicolor/256x256/apps" "$APPDIR/usr/share/doc/bicam/samples"
install -m 755 target/release/bicam "$APPDIR/usr/bin/bicam"
strip "$APPDIR/usr/bin/bicam"
install -m 644 packaging/bicam.desktop "$APPDIR/usr/share/applications/bicam.desktop"
install -m 644 packaging/bicam.desktop "$APPDIR/bicam.desktop"
install -m 644 assets/icon.png "$APPDIR/usr/share/icons/hicolor/256x256/apps/bicam.png"
# every size a desktop asks for, so none has to be scaled from another
for size in 16 24 32 48 64 96 128 512; do
    if [ -f "assets/icons/bicam-$size.png" ]; then
        install -D -m 644 "assets/icons/bicam-$size.png" "$APPDIR/usr/share/icons/hicolor/${size}x${size}/apps/bicam.png"
    fi
done
[ -f assets/bicam.svg ] && install -D -m 644 assets/bicam.svg "$APPDIR/usr/share/icons/hicolor/scalable/apps/bicam.svg"
install -m 644 assets/icon.png "$APPDIR/bicam.png"
ln -s bicam.png "$APPDIR/.DirIcon"
install -m 644 QUICKSTART.md README.md "$APPDIR/usr/share/doc/bicam/"
install -m 644 samples/* "$APPDIR/usr/share/doc/bicam/samples/"
cat > "$APPDIR/AppRun" <<'APPRUN'
#!/bin/sh
# start BiCAM from wherever the AppImage is mounted
HERE="$(dirname "$(readlink -f "$0")")"
exec "$HERE/usr/bin/bicam" "$@"
APPRUN
chmod 755 "$APPDIR/AppRun"

# ---- the runtime: the small program at the front that mounts the rest --------
RUNTIME="$WORK/runtime"
if [ -n "${APPIMAGE_RUNTIME:-}" ]; then
    cp "$APPIMAGE_RUNTIME" "$RUNTIME"
else
    DONOR="${1:?give an existing AppImage to take the runtime from, or set APPIMAGE_RUNTIME}"
    python3 - "$DONOR" "$RUNTIME" <<'PY'
import struct, sys
donor, out = sys.argv[1], sys.argv[2]
data = open(donor, "rb").read()
assert data[:4] == b"\x7fELF" and data[8:11] == b"AI\x02", "not a type-2 AppImage"
shoff = struct.unpack("<Q", data[0x28:0x30])[0]
shentsize, shnum, shstrndx = struct.unpack("<HHH", data[0x3A:0x40])
end = shoff + shentsize * shnum          # the runtime is the ELF file at the front
runtime = bytearray(data[:end])
assert data[end:end + 4] == b"hsqs", "no squashfs after the runtime"
# blank the donor's update information and signature, which are not ours
def section(i):
    o = shoff + i * shentsize
    name, _, _, _, off, size = struct.unpack("<IIQQQQ", runtime[o:o + 40])
    return name, off, size
_, str_off, _ = section(shstrndx)
for i in range(shnum):
    name, off, size = section(i)
    label = runtime[str_off + name:runtime.index(b"\0", str_off + name)].decode()
    if label in (".upd_info", ".sha256_sig", ".sig_key"):
        runtime[off:off + size] = bytes(size)
open(out, "wb").write(runtime)
print(f"runtime: {end} bytes from {donor.split('/')[-1]}")
PY
fi

# ---- squash the AppDir and put the runtime in front --------------------------
mksquashfs "$APPDIR" "$WORK/app.squashfs" -root-owned -noappend -comp zstd -Xcompression-level 19 -b 1M -quiet
mkdir -p dist
cat "$RUNTIME" "$WORK/app.squashfs" > "$OUT"
chmod 755 "$OUT"
echo "built $OUT ($(du -h "$OUT" | cut -f1))"
