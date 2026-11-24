# Packaging BiCAM

Both packages are built on Linux and land in `dist/`.

## Linux AppImage

```bash
packaging/build-appimage.sh /path/to/any-existing.AppImage
```

The argument is any type-2 AppImage already on the machine: the standard
AppImage runtime (the small launcher at the front of every AppImage) is taken
from it, so nothing has to be downloaded. Alternatively set `APPIMAGE_RUNTIME`
to a runtime file. Needs `mksquashfs` (package `squashfs-tools`) and `python3`.

Result: `dist/BiCAM-<version>-x86_64.AppImage`. Make it executable and run it.
It contains the program, the icon, a desktop entry, the guide and the samples.

## Windows executable

```bash
rustup target add x86_64-pc-windows-gnu      # once
packaging/build-windows.sh
```

This cross-compiles from Linux and links with Rust's own linker. It needs the
MinGW-w64 libraries and a dlltool:

- **Libraries**: either `sudo apt install mingw-w64`, or without installing
  anything:

  ```bash
  mkdir -p tools/mingw/debs && cd tools/mingw/debs
  apt-get download mingw-w64-x86-64-dev gcc-mingw-w64-x86-64-posix
  cd .. && for d in debs/*.deb; do dpkg-deb -x "$d" root; done
  ```

- **dlltool**: `llvm-dlltool` (package `llvm`) or MinGW's own.

Result: `dist/bicam-<version>-windows-x86_64.exe`, a single file that needs
nothing installed beside it, and `dist/BiCAM-<version>-windows-x86_64.zip`
with the program, the guide and the samples.

The executable has no embedded file icon (that needs a resource compiler); the
window and taskbar icon are set by the program when it runs.
