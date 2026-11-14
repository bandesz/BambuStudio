#!/usr/bin/env bash
# Build Bambu Studio on macOS. Invoked by `mise build` and `mise build-deps`.
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
if [ -n "${MAC_BUILD_ROOT:-}" ]; then
    ROOT="$MAC_BUILD_ROOT"
fi

target="${1:-slicer}"
case "$target" in
    slicer|deps) ;;
    *)
        echo "error: unknown build target: ${target} (expected slicer or deps)" >&2
        exit 1
        ;;
esac

os="$(uname -s)"
if [ "$os" != "Darwin" ]; then
    echo "error: Bambu Studio builds on macOS only (found ${os})" >&2
    exit 1
fi

if ! cmake_version="$(cmake --version 2>/dev/null | head -n 1)"; then
    cmake_version=""
fi
case "$cmake_version" in
    "cmake version 3.31."*) ;;
    "")
        echo "error: cmake 3.31 is required (found none). Run: mise install" >&2
        exit 1
        ;;
    *)
        echo "error: cmake 3.31 is required (found ${cmake_version}). Run: mise install" >&2
        exit 1
        ;;
esac

if ! xcode-select -p >/dev/null 2>&1; then
    echo "error: Xcode command line tools not found. Install Xcode from the App Store, then run: xcode-select --install" >&2
    exit 1
fi

arch="$(uname -m)"
export ARCH="$arch"

# Xcode point releases remove the previous SDK, but CMake caches and dep
# packages keep absolute paths such as MacOSX27.0.sdk. Point those at the
# unversioned MacOSX.sdk, which Xcode keeps as the current SDK.
rewrite_stale_sdk_paths() {
    local sdkroot="${MAC_SDK_ROOT:-/Applications/Xcode.app/Contents/Developer/Platforms/MacOSX.platform/Developer/SDKs}"
    if [ ! -d "${sdkroot}/MacOSX.sdk" ]; then
        return 0
    fi
    local deps="${ROOT}/deps/build/${arch}"
    # Follow the prefix symlink only. Skip libraries and headers, and leave
    # timestamps alone when all SDK references are current.
    {
        printf '%s\0' "$ROOT/build/$arch/CMakeCache.txt" "$deps/CMakeCache.txt"
        if [ -d "$deps/BambuStudio_deps" ]; then
            find -H "$deps/BambuStudio_deps" -type f \( -name '*.cmake' -o -name '*.pc' -o -name '*-config' \) -print0
        fi
    } | MAC_SDK_ROOT_FOR_REWRITE="$sdkroot" perl -0ne '
        chomp;
        next unless -f;
        open my $in, "<", $_ or die "$_: $!";
        my $text = do { local $/; <$in> };
        close $in;
        next unless $text =~ /MacOSX\d/;
        my $old = $text;
        $text =~ s{(MacOSX\d[\d.]*\.sdk)}{
            my $name = $1;
            -d "$ENV{MAC_SDK_ROOT_FOR_REWRITE}/$name" ? $name : "MacOSX.sdk";
        }ge;
        next if $old eq $text;
        open my $out, ">", $_ or die "$_: $!";
        print $out $text or die "$_: $!";
        close $out or die "$_: $!";
    '
}
rewrite_stale_sdk_paths

sentinel="${ROOT}/deps/build/${arch}/BambuStudio_deps/usr/local"
require_dep_tools() {
    local missing=()
    require_tool() {
        local bin="$1" formula="$2"
        if ! command -v "$bin" >/dev/null 2>&1; then
            missing+=("$formula")
        fi
    }
    require_tool automake automake
    require_tool makeinfo texinfo
    require_tool nasm nasm
    require_tool yasm yasm
    require_tool x264 x264
    require_tool msgfmt gettext
    if [ "${#missing[@]}" -gt 0 ]; then
        echo "error: missing tools: ${missing[*]}" >&2
        echo "Install them with: brew install ${missing[*]}" >&2
        exit 1
    fi
}
incomplete="$ROOT/deps/build/$arch/.deps-incomplete"
if [ "$target" = "deps" ] || [ ! -d "$sentinel" ] || [ -f "$incomplete" ]; then
    require_dep_tools
    mkdir -p "$ROOT/deps/build/$arch"
    touch "$incomplete"
    "$ROOT/BuildMac.sh" -d -t 12.0
    rm -f "$incomplete"
fi

if [ "$target" = "deps" ]; then
    exit 0
fi
"$ROOT/BuildMac.sh" -s -t 12.0
