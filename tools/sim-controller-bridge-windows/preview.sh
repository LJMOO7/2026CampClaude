#!/bin/bash
# Renders the Windows pop-up to build/preview-*.png (works on macOS with Mono).
set -euo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
mkdir -p "$HERE/build"
csc -nologo -langversion:7.3 -out:"$HERE/build/Preview.exe" -r:System.Drawing.dll -r:System.Web.Extensions.dll \
  "$HERE/tests/Preview.cs" "$HERE/src/PopupPainter.cs" "$HERE/src/Icons.cs" "$HERE/src/Core.cs"
mono "$HERE/build/Preview.exe" "$HERE/build"
