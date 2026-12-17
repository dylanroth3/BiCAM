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
  apt-get download mingw-w64-x86-64-dev gcc-mingw-w64-x86-64-posix mingw-w64-common
  cd .. && for d in debs/*.deb; do dpkg-deb -x "$d" root; done
  ```

- **dlltool**: `llvm-dlltool` (package `llvm`) or MinGW's own.

- **A C compiler for Windows**: the library the update check talks to GitHub
  with has some C in it. MinGW's `x86_64-w64-mingw32-gcc` is used where it is
  installed; otherwise `clang` and `llvm-ar`, with MinGW's headers (package
  `mingw-w64-common`, in the list above).

Result: `dist/bicam-<version>-windows-x86_64.exe`, a single file that needs
nothing installed beside it, and `dist/BiCAM-<version>-windows-x86_64.zip`
with the program, the guide and the samples.

The executable has no embedded file icon (that needs a resource compiler); the
window and taskbar icon are set by the program when it runs.

## Making a release

BiCAM looks for its newest release on GitHub and replaces itself with it (see
`src/update.rs`), so a release has to be made the way it expects:

1. Put the new version number in `Cargo.toml` (`version = "0.2.0"`). A copy
   only takes a release whose number is higher than its own.
2. Build both packages, as above.
3. Commit, tag the commit `v0.2.0`, and push both. GitHub then runs the tests
   on the tag (`.github/workflows/tests.yml`).

   ```bash
   git tag v0.2.0
   git push origin main v0.2.0
   ```

4. Wait for a green tick beside **v0.2.0** on the repository's Actions page. If
   the tests fail, do not publish: fix it and use the next version number.
   Nothing stops a release being published with the tests failing, so this
   step is yours to keep.
5. Publish a GitHub release for that tag, with these files from `dist/`
   attached under the names they were built with:
   - `BiCAM-0.2.0-x86_64.AppImage` (taken by copies running as an AppImage)
   - `bicam-0.2.0-windows-x86_64.exe` (taken by copies running on Windows)
   - `BiCAM-0.2.0-windows-x86_64.zip` (for people; no copy fetches it)

   ```bash
   gh release create v0.2.0 --verify-tag dist/BiCAM-0.2.0-x86_64.AppImage dist/bicam-0.2.0-windows-x86_64.exe dist/BiCAM-0.2.0-windows-x86_64.zip --title "BiCAM 0.2.0" --notes "What changed"
   ```

   The notes are shown in Help > Check for updates. Drafts and pre-releases
   are not offered to anyone.
6. Try it from a copy of the release before: `--as-version` makes a copy look
   as if it were an older one.

   ```bash
   cp dist/BiCAM-0.2.0-x86_64.AppImage /tmp/try.AppImage
   /tmp/try.AppImage --update --as-version 0.0.1
   ```

Every copy that is set to install updates by itself takes the release the next
time it starts, so what is published reaches people's machines without their
doing anything: build it from a clean tree, and only publish what the tests
have passed.
