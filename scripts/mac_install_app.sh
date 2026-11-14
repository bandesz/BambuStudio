#!/usr/bin/env bash
# Copy the macOS app bundle produced by `mise build` to /Applications.
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
if [ -n "${MAC_BUILD_ROOT:-}" ]; then
    ROOT="$MAC_BUILD_ROOT"
fi
DEST_DIR="${MAC_INSTALL_DEST:-/Applications}"

os="$(uname -s)"
if [ "$os" != "Darwin" ]; then
    echo "error: Bambu Studio installs on macOS only (found ${os})" >&2
    exit 1
fi

arch="$(uname -m)"
src="${ROOT}/build/${arch}/BambuStudio/BambuStudio.app"
if [ ! -d "$src" ]; then
    echo "error: build/${arch}/BambuStudio/BambuStudio.app not found. Run: mise build" >&2
    exit 1
fi

dest="${DEST_DIR}/BambuStudio.app"
stage="$(mktemp -d "$DEST_DIR/.BambuStudio.XXXXXXXX")"
cleanup() {
    if [ -e "$stage/previous" ] || [ -L "$stage/previous" ]; then
        if [ ! -e "$dest" ] && [ ! -L "$dest" ]; then
            mv "$stage/previous" "$dest" || return 1
        fi
    fi
    rm -rf "$stage"
}
trap cleanup EXIT
ditto "$src" "$stage/new.app"
contents="$stage/new.app/Contents"
if [ ! -f "$contents/Info.plist" ] || [ ! -x "$contents/MacOS/BambuStudio" ] ||
   [ ! -d "$contents/Resources/profiles" ]; then
    echo "error: incomplete application bundle. Run: mise build" >&2
    exit 1
fi

# Keep both renames on the destination volume. The exit trap restores the
# previous bundle if the second rename fails.
if [ -e "$dest" ] || [ -L "$dest" ]; then
    mv "$dest" "$stage/previous"
fi
mv "$stage/new.app" "$dest"
