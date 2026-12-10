#!/bin/bash
# Builds the Windows version of Sim Controller Bridge from macOS or Linux, using Mono's
# C# compiler. Output: build/Sim Controller Bridge (Windows).zip with the .exe and SDL2.dll.
# It runs on Windows 10/11 with the built-in .NET Framework 4.8; nothing to install.
# Usage: tools/sim-controller-bridge-windows/build.sh
set -euo pipefail

HERE="$(cd "$(dirname "$0")" && pwd)"
BUILD="$HERE/build"
NAME="Sim Controller Bridge"
SDL_VERSION="2.30.9"
SDL_SHA256="58f0a2af6653445b48e58ace6890fbe237bf76452c9743e800358d6b935ded64"
mkdir -p "$BUILD/sdl" "$BUILD/app"

# SDL2 reads Xbox, PlayStation and Nintendo controllers on Windows.
if [ ! -f "$BUILD/sdl/SDL2.dll" ]; then
  echo "Downloading SDL2 $SDL_VERSION..."
  curl -sSfL -o "$BUILD/sdl/sdl.zip" \
    "https://github.com/libsdl-org/SDL/releases/download/release-$SDL_VERSION/SDL2-$SDL_VERSION-win32-x64.zip"
  (cd "$BUILD/sdl" && unzip -o -q sdl.zip)
fi
echo "$SDL_SHA256  $BUILD/sdl/SDL2.dll" | shasum -a 256 -c --quiet

REFS="-r:System.dll -r:System.Core.dll -r:System.Drawing.dll -r:System.Windows.Forms.dll -r:System.Web.Extensions.dll -r:System.Net.Http.dll"

echo "Drawing the icon..."
csc -nologo -langversion:7.3 -out:"$BUILD/MakeIcon.exe" $REFS \
  "$HERE/tools/MakeIconMain.cs" "$HERE/src/"*.cs -main:MakeIconMain
mono "$BUILD/MakeIcon.exe" "$BUILD/AppIcon.ico"

# Microsoft's .NET Framework 4.8 reference assemblies, so the exe only uses
# methods that exist on Windows. (Mono's own "4.8-api" set includes newer
# overloads, like String.Split(char, StringSplitOptions), that Windows lacks.)
REF_VERSION="1.0.3"
REF_SHA256="8a7e348538e7eb91351696911689f49e3d4f63f8bab517432bbe159b8b1104a2"
REF="$BUILD/refasm/build/.NETFramework/v4.8"
if [ ! -f "$REF/mscorlib.dll" ]; then
  echo "Downloading .NET Framework 4.8 reference assemblies..."
  mkdir -p "$BUILD/refasm"
  curl -sSfL -o "$BUILD/refasm.nupkg" \
    "https://api.nuget.org/v3-flatcontainer/microsoft.netframework.referenceassemblies.net48/$REF_VERSION/microsoft.netframework.referenceassemblies.net48.$REF_VERSION.nupkg"
  echo "$REF_SHA256  $BUILD/refasm.nupkg" | shasum -a 256 -c --quiet
  (cd "$BUILD/refasm" && unzip -o -q ../refasm.nupkg)
fi

echo "Compiling..."
rm -rf "$BUILD/app" && mkdir -p "$BUILD/app"
# Full paths: given bare names, Mono's csc would pick up Mono's own libraries first.
WINREFS=()
for a in mscorlib System System.Core System.Drawing System.Windows.Forms System.Web.Extensions System.Net.Http; do
  WINREFS+=("-r:$REF/$a.dll")
done
csc -nologo -noconfig -nostdlib "${WINREFS[@]}" \
  -langversion:7.3 -optimize+ -target:winexe -platform:x64 \
  -out:"$BUILD/app/SimControllerBridge.exe" -win32icon:"$BUILD/AppIcon.ico" -win32manifest:"$HERE/src/app.manifest" \
  "$HERE/src/"*.cs
# Check: every method the exe calls must exist in the Windows reference set.
if command -v monodis >/dev/null && monodis --memberref "$BUILD/app/SimControllerBridge.exe" | grep -q 'StringSplitOptions)'; then
  echo "error: the exe uses a String.Split overload that Windows doesn't have" >&2; exit 1
fi
cp "$BUILD/sdl/SDL2.dll" "$BUILD/app/"
cp "$BUILD/sdl/README-SDL.txt" "$BUILD/app/"
cat > "$BUILD/app/README.txt" <<'TXT'
Sim Controller Bridge for Windows

Feeds game controllers (Xbox, PlayStation, Switch) and the keyboard into the WPILib
robot simulator, and acts as its Driver Station.

1. Keep SimControllerBridge.exe and SDL2.dll together in one folder.
2. Double-click SimControllerBridge.exe. It runs in the system tray: its icon is
   by the clock, or under the ^ arrow next to it.
3. Click the icon to open the controls; click anywhere else to hide them.
   Drag the icon out of the ^ panel onto the taskbar to keep it in view.

If Windows SmartScreen warns about an unknown app, click "More info", then "Run anyway".
Settings and window layouts: %APPDATA%\Sim Controller Bridge
TXT
rm -f "$BUILD/$NAME (Windows).zip"
(cd "$BUILD/app" && zip -q -r "$BUILD/$NAME (Windows).zip" .)
echo "Done: $BUILD/$NAME (Windows).zip"
