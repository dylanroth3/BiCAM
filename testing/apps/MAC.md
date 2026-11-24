# The Mac package is not here

There is no `.dmg` in this folder, because one could not be made on the
computer the others were built on.

A Mac program has to be linked against Apple's own libraries (AppKit, OpenGL
and the rest). Those come only with Xcode's command line tools, on a Mac, and
Apple's licence does not allow them to be copied to another system. So the Mac
package has to be built on a Mac.

## To make it

On a Mac, with the project folder copied over:

    xcode-select --install          # once: Apple's build tools
    curl https://sh.rustup.rs -sSf | sh   # once: Rust
    packaging/build-macos.sh

That writes `dist/BiCAM-<version>-macos-<arm64 or x86_64>.dmg`: a disk image
holding `BiCAM.app` and a shortcut to Applications to drag it onto.

**The script has never been run.** It was written on Linux alongside the two
that do work. Expect to have to put something right the first time.

The app it makes is not signed, so the first time it is opened macOS will
refuse a double-click: right-click it and choose Open.
