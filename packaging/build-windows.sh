#!/usr/bin/env bash
# Build dist/BiCAM-<version>-windows-x86_64.zip (bicam.exe plus the guide and samples).
#
# Cross-compiles from Linux. Needs:
#   rustup target add x86_64-pc-windows-gnu
#   the MinGW-w64 libraries, either installed (sudo apt install mingw-w64) or
#   unpacked under tools/mingw/root (see packaging/README.md)
#   a dlltool: llvm-dlltool (from LLVM) or x86_64-w64-mingw32-dlltool
# Rust's own linker (rust-lld) does the linking, so no MinGW compiler is run.
set -euo pipefail
cd "$(dirname "$0")/.."

VERSION=$(grep -m1 '^version' Cargo.toml | cut -d'"' -f2)
TARGET=x86_64-pc-windows-gnu

# where the Windows import libraries and the C runtime start-up files are
if [ -d tools/mingw/root/usr/x86_64-w64-mingw32/lib ]; then
    PREFIX="$PWD/tools/mingw/root/usr"
else
    PREFIX=/usr
fi
MINGW_LIB="$PREFIX/x86_64-w64-mingw32/lib"
GCC_LIB=$(ls -d "$PREFIX"/lib/gcc/x86_64-w64-mingw32/*-posix 2>/dev/null | tail -1)
[ -f "$MINGW_LIB/libmingw32.a" ] && [ -n "$GCC_LIB" ] || { echo "MinGW-w64 libraries not found" >&2; exit 1; }

LLD="$(rustc --print sysroot)/lib/rustlib/$(rustc -vV | sed -n 's/^host: //p')/bin/rust-lld"
export CARGO_TARGET_X86_64_PC_WINDOWS_GNU_LINKER="$LLD"
# flags are separated by the unit-separator character, so paths may contain spaces
SEP=$'\x1f'
# some Windows libraries are linked by name only, which needs a dlltool:
# MinGW's if it is installed, otherwise LLVM's
DLLTOOL=$(command -v x86_64-w64-mingw32-dlltool || command -v llvm-dlltool || ls /usr/bin/llvm-dlltool-* 2>/dev/null | sort -V | tail -1 || true)
[ -n "$DLLTOOL" ] || { echo "no dlltool found (install llvm or binutils-mingw-w64-x86-64)" >&2; exit 1; }
# crt2.o is the C runtime's start-up code, which a compiler driver would add by itself
export CARGO_ENCODED_RUSTFLAGS="-Clinker-flavor=ld.lld${SEP}-Cdlltool=${DLLTOOL}${SEP}-Lnative=${MINGW_LIB}${SEP}-Lnative=${GCC_LIB}${SEP}-Clink-arg=${MINGW_LIB}/crt2.o"

# The update check's TLS library (ring) has some C in it, so a C compiler for Windows is needed as well: MinGW's
# own gcc where it is installed, or else clang with MinGW's headers. The flags are split at spaces, so the headers
# are reached through a link whose path has none in it.
INC_DIR=""
if ! command -v x86_64-w64-mingw32-gcc >/dev/null; then
    CLANG=$(command -v clang || ls /usr/bin/clang-[0-9]* 2>/dev/null | sort -V | tail -1 || true)
    LLVM_AR=$(command -v llvm-ar || ls /usr/bin/llvm-ar-* 2>/dev/null | sort -V | tail -1 || true)
    [ -n "$CLANG" ] && [ -n "$LLVM_AR" ] || { echo "no C compiler for Windows found (install mingw-w64, or clang and llvm)" >&2; exit 1; }
    [ -f "$PREFIX/x86_64-w64-mingw32/include/stdio.h" ] || { echo "MinGW-w64 headers not found (package mingw-w64-common)" >&2; exit 1; }
    INC_DIR=$(mktemp -d)
    ln -s "$PREFIX/x86_64-w64-mingw32/include" "$INC_DIR/include"
    export CC_x86_64_pc_windows_gnu="$CLANG" AR_x86_64_pc_windows_gnu="$LLVM_AR"
    export CFLAGS_x86_64_pc_windows_gnu="--target=x86_64-w64-mingw32 -isystem $INC_DIR/include"
fi

# ---- the program's icon, as Windows shows it on the file: made into an object the linker takes ----
# (LLVM's resource tools do this; without them the program is built all the same, with no icon on its file.
#  The window and the taskbar have the icon either way: that one is inside the program.)
RC=$(command -v llvm-rc || ls /usr/bin/llvm-rc-* 2>/dev/null | sort -V | tail -1 || true)
CVTRES=$(command -v llvm-cvtres || ls /usr/bin/llvm-cvtres-* 2>/dev/null | sort -V | tail -1 || true)
ICON_OBJ=""
if [ -n "$RC" ] && [ -n "$CVTRES" ] && [ -f assets/bicam.ico ]; then
    RES_DIR=$(mktemp -d)
    cp assets/bicam.ico "$RES_DIR/bicam.ico"
    printf '1 ICON "bicam.ico"\n' > "$RES_DIR/bicam.rc"
    if (cd "$RES_DIR" && "$RC" /FO bicam.res bicam.rc >/dev/null 2>&1 && "$CVTRES" /MACHINE:X64 /OUT:bicam_res.o bicam.res >/dev/null 2>&1); then
        ICON_OBJ="$RES_DIR/bicam_res.o"
        export CARGO_ENCODED_RUSTFLAGS="${CARGO_ENCODED_RUSTFLAGS}${SEP}-Clink-arg=${ICON_OBJ}"
    else
        echo "note: the icon could not be made into a resource; building without it on the file" >&2
    fi
fi

cargo build --release --target "$TARGET"

# ---- a folder to zip: the program, the guide, the samples ----------------------
WORK=$(mktemp -d)
trap 'rm -rf "$WORK" ${INC_DIR:+"$INC_DIR"}' EXIT
NAME="BiCAM-${VERSION}-windows-x86_64"
mkdir -p "$WORK/$NAME/samples" dist
cp "target/$TARGET/release/bicam.exe" "$WORK/$NAME/bicam.exe"
cp QUICKSTART.md README.md "$WORK/$NAME/"
cp assets/bicam.ico "$WORK/$NAME/bicam.ico"
cp samples/* "$WORK/$NAME/samples/"
cp "$WORK/$NAME/bicam.exe" "dist/bicam-${VERSION}-windows-x86_64.exe"
(cd "$WORK" && python3 -c "import shutil,sys; shutil.make_archive(sys.argv[1], 'zip', '.', sys.argv[1])" "$NAME")
mv "$WORK/$NAME.zip" dist/
echo "built dist/bicam-${VERSION}-windows-x86_64.exe ($(du -h "dist/bicam-${VERSION}-windows-x86_64.exe" | cut -f1)) and dist/$NAME.zip"
