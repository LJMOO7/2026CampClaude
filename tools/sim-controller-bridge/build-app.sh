#!/bin/bash
# Builds "Sim Controller Bridge.app" (a menu bar app) and installs it in /Applications.
# Usage: tools/sim-controller-bridge/build-app.sh
#
# After a rebuild, macOS asks again for Input Monitoring and Accessibility,
# because the app's signature changes. The app prompts for them on launch.
set -euo pipefail

HERE="$(cd "$(dirname "$0")" && pwd)"
NAME="Sim Controller Bridge"
EXE="SimControllerBridge"
BUILD="$HERE/build"
APP="$BUILD/$NAME.app"
DEST="/Applications/$NAME.app"

rm -rf "$APP" "$BUILD/AppIcon.iconset"
mkdir -p "$APP/Contents/MacOS" "$APP/Contents/Resources"

echo "Compiling..."
swiftc -O "$HERE/SimControllerBridge.swift" -o "$APP/Contents/MacOS/$EXE"

echo "Drawing the icon..."
swift "$HERE/make-icon.swift" "$BUILD/AppIcon.iconset"
iconutil -c icns "$BUILD/AppIcon.iconset" -o "$APP/Contents/Resources/AppIcon.icns"

cat > "$APP/Contents/Info.plist" <<PLIST
<?xml version="1.0" encoding="UTF-8"?>
<!DOCTYPE plist PUBLIC "-//Apple//DTD PLIST 1.0//EN" "http://www.apple.com/DTDs/PropertyList-1.0.dtd">
<plist version="1.0">
<dict>
  <key>CFBundleName</key>              <string>$NAME</string>
  <key>CFBundleDisplayName</key>       <string>$NAME</string>
  <key>CFBundleIdentifier</key>        <string>org.simcontrollerbridge.app</string>
  <key>CFBundleExecutable</key>        <string>$EXE</string>
  <key>CFBundleIconFile</key>          <string>AppIcon</string>
  <key>CFBundlePackageType</key>       <string>APPL</string>
  <key>CFBundleShortVersionString</key><string>1.1</string>
  <key>CFBundleVersion</key>           <string>2</string>
  <key>LSMinimumSystemVersion</key>    <string>13.0</string>
  <!-- Menu bar only: no Dock icon, no app menu. -->
  <key>LSUIElement</key>               <true/>
  <key>NSHighResolutionCapable</key>   <true/>
</dict>
</plist>
PLIST

# Ad-hoc signature so macOS can remember the permissions you grant.
codesign --force --sign - "$APP"

echo "Installing to $DEST ..."
# Quit a running copy first (including the older "FRC Controller Bridge"), so it can be replaced.
pkill -f "/$EXE\$" 2>/dev/null || true
pkill -f "FRC Controller Bridge.app/Contents/MacOS/" 2>/dev/null || true
rm -rf "/Applications/FRC Controller Bridge.app"
rm -rf "$DEST"
cp -R "$APP" "$DEST"
# A rebuild changes the ad-hoc signature, so macOS's saved permissions no longer
# match this app (they still look switched on, but do nothing). Clear them so the
# app's launch prompts ask again cleanly. Only touches this app's entries.
tccutil reset Accessibility org.simcontrollerbridge.app >/dev/null 2>&1 || true
tccutil reset ListenEvent org.simcontrollerbridge.app >/dev/null 2>&1 || true
# Refresh Finder's icon cache for the app.
touch "$DEST"
echo "Done. Open \"$NAME\" from Applications; its icon appears in the menu bar."
