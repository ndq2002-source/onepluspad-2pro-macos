#!/bin/bash
# SPDX-License-Identifier: BSD-2-Clause-Patent
set -eu
out=$1
sdk=$2
app=$out/ErhaiPointer.app/Contents
mkdir -p "$app/MacOS"
python3 drivers/board/erhai/touch/board-header.py boards/erhai/board.toml "$out/TouchBoard.h"
clang++ -std=c++17 -target arm64-apple-macos14.0 -isysroot "$sdk" -O2 -Wall -Wextra -Werror \
  -fno-exceptions -fobjc-arc -I"$out" -c userland/pointer/ErhaiPointer.mm -o "$out/pointer.o"
ld64.lld -arch arm64 -platform_version macos 14.0 26.1 -syslibroot "$sdk" -o "$app/MacOS/ErhaiPointer" \
  "$out/pointer.o" -framework ApplicationServices -framework Cocoa -framework CoreGraphics -framework IOKit -framework CoreFoundation -lobjc -lc++ -lSystem
python3 - "$app/Info.plist" <<'PY'
import plistlib
import sys
with open(sys.argv[1], 'wb') as output:
    plistlib.dump(dict(CFBundleExecutable='ErhaiPointer', CFBundleName='ErhaiPointer',
                      CFBundleIdentifier='org.erhai.pointer', CFBundlePackageType='APPL',
                      CFBundleVersion='15', CFBundleShortVersionString='2.1.0', LSUIElement=True,
                      LSMultipleInstancesProhibited=True), output)
PY
