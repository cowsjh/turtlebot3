#!/bin/bash
# Build the real OpenCR firmware from the same vendored sources and turtlebot.patch the virtual board compiles, minus
# the boot melody (sensors.makeMelody(1) at the end of setup()) and the power-off beeps, and upload it with arduino-cli.
#   firmware/flash.sh [/dev/ttyACM0]      (close the Arduino IDE serial monitor first)
# Needs arduino-cli with the OpenCR 1.5.3 board package (OpenCR:OpenCR:OpenCR).
set -euo pipefail
PORT=${1:-/dev/ttyACM0}
HERE=$(cd "$(dirname "$0")" && pwd)
VENDOR=$HERE/../exts/turtlebot.vopencr/native/vendor
(cd "$VENDOR" && sha256sum --quiet -c ../VENDOR.sha256)
T=$(mktemp -d); trap 'rm -rf "$T"' EXIT
cp -r "$VENDOR/turtlebot3_ros2" "$T/lib"
patch -s -p1 -d "$T/lib" < "$VENDOR/../turtlebot.patch"  # 10 ms update, merged servo reads (also in the virtual board)
F=$T/lib/src/turtlebot3/turtlebot3.cpp  # upstream file has CRLF line endings
grep -q '^  sensors.makeMelody(1);' "$F"
sed -i 's|^  sensors.makeMelody(1);|  // sensors.makeMelody(1);  (turtlebot: boot melody removed)|' "$F"
! grep -q '^  sensors.makeMelody(1)' "$F"
# Low-battery alarm: keep it for a real low battery (5-11 V), drop the beeps when the 12 V switch is turned
# off with USB still connected (the averaged voltage is then near 0 V when the state machine reaches WARNING).
D=$T/lib/src/turtlebot3/turtlebot3_diagnosis.cpp
grep -q '^        if(alram_state)$' "$D"
sed -i 's|^        if(alram_state)$|        if(alram_state \&\& battery_voltage_raw >= 5.0)  // turtlebot: no beep at power off|' "$D"
mkdir "$T/turtlebot3_manipulation"
cp "$VENDOR/turtlebot3_ros2/examples/turtlebot3_manipulation/turtlebot3_manipulation.ino" "$T/turtlebot3_manipulation/"
arduino-cli compile --fqbn OpenCR:OpenCR:OpenCR --library "$T/lib" "$T/turtlebot3_manipulation"
arduino-cli upload --fqbn OpenCR:OpenCR:OpenCR -p "$PORT" "$T/turtlebot3_manipulation"
