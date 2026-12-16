#!/bin/bash
# Build the standalone measurement client with the board's isolated toolchain.
set -euo pipefail
cd "$(dirname "$0")/.."
[[ ${1:-} =~ ^v[0-9]+$ ]] || { echo "usage: $0 vNNN" >&2; exit 2; }
out=out/"$1"-verify
mkdir -p "$out"
w="$PWD"/.cache/pad-metal-linux
export PAD_METAL_LLVM="$w/llvm-apt/sysroot/usr/lib/llvm-24/bin"
export LD_LIBRARY_PATH="$w/llvm-apt/sysroot/usr/lib/x86_64-linux-gnu:$PAD_METAL_LLVM/../lib"
sdk="$w/sdk-extract/Library/Developer/CommandLineTools/SDKs/MacOSX27.2.sdk"
"$w/bin/clang" -target arm64-apple-macos27.0 -isysroot "$sdk" -O2 -fobjc-arc -fblocks -Wall -Werror \
  -framework AppKit -framework QuartzCore -framework Foundation -framework Metal -framework CoreGraphics \
  -o "$out/PadDisplayBench" tools/PadDisplayBench.m
"$w/bin/ldid-metal" -S -Hsha256 -Iorg.unixnu.PadDisplayBench "$out/PadDisplayBench"
"$w/bin/clang" -target arm64-apple-macos27.0 -isysroot "$sdk" -O2 -fobjc-arc -fblocks -Wall -Werror \
  -framework Foundation -framework Metal -o "$out/PadTransfer" tools/PadTransfer.m
"$w/bin/ldid-metal" -S -Hsha256 -Iorg.unixnu.PadTransfer "$out/PadTransfer"
"$w/bin/clang" -target arm64-apple-macos27.0 -isysroot "$sdk" -O2 -fobjc-arc -fblocks -Wall -Werror \
  -Wno-deprecated-declarations -framework AppKit -framework Metal -framework AVFoundation -framework CoreVideo -framework CoreMedia \
  -framework CoreFoundation -framework IOSurface -framework QuartzCore -framework Foundation -framework CoreGraphics \
  -o "$out/PadDisplayMedia" tools/PadDisplayMedia.m
"$w/bin/ldid-metal" -S -Hsha256 -Iorg.unixnu.PadDisplayMedia "$out/PadDisplayMedia"
"$w/bin/clang" -target arm64-apple-macos27.0 -isysroot "$sdk" -O2 -fobjc-arc -Wall -Werror \
  -Wno-deprecated-declarations -framework Foundation -framework CoreGraphics \
  -o "$out/PadDisplayColor" tools/PadDisplayColor.m
"$w/bin/ldid-metal" -S -Hsha256 -Iorg.unixnu.PadDisplayColor "$out/PadDisplayColor"
python3 scripts/build_pad_imageblock.py "$out/pad_slices.metallib"
"$w/bin/clang" -target arm64-apple-macos27.0 -isysroot "$sdk" -O2 -fobjc-arc -fblocks -Wall -Werror \
  -framework Foundation -framework Metal -o "$out/PadImageblock" tools/PadImageblock.m
"$w/bin/ldid-metal" -S -Hsha256 -Iorg.unixnu.PadImageblock "$out/PadImageblock"
"$w/bin/clang" -target arm64-apple-macos27.0 -isysroot "$sdk" -O2 -fobjc-arc -fblocks -Wall -Werror \
  -framework Foundation -framework Metal -framework AppKit -framework QuartzCore -framework IOSurface \
  -o "$out/PadDpuAlias" tools/PadDpuAlias.m
"$w/bin/ldid-metal" -S -Hsha256 -Iorg.unixnu.PadDpuAlias "$out/PadDpuAlias"
"$w/bin/clang" -target arm64-apple-macos27.0 -isysroot "$sdk" -O2 -fobjc-arc -Wall -Werror \
  -Wno-deprecated-declarations -framework Foundation -framework IOSurface -framework CoreFoundation \
  -o "$out/PadUbwcInspect" tools/PadUbwcInspect.m
"$w/bin/ldid-metal" -S -Hsha256 -Iorg.unixnu.PadUbwcInspect "$out/PadUbwcInspect"
