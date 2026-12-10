#!/bin/bash
# Runs the Windows bridge's shared-logic tests on this machine with Mono.
# Usage: tools/sim-controller-bridge-windows/test.sh [--sim]
#   --sim  also drives a robot simulator that's already running (./gradlew simulateJava)
set -euo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
OUT="$HERE/build/tests"
mkdir -p "$OUT"
csc -nologo -langversion:7.3 -out:"$OUT/CoreTests.exe" \
  -r:System.Web.Extensions.dll -r:System.Net.Http.dll \
  "$HERE/src/Core.cs" "$HERE/tests/CoreTests.cs" "$HERE/tests/FakeSimServer.cs" "$HERE/tests/SimTests.cs"
mono "$OUT/CoreTests.exe" "$@"
