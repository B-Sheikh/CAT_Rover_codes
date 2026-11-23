#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
profile="${1:-dual}"
if [[ "$profile" == dual ]]; then
  exec ./scripts/build_dual_firmware.sh
fi
if [[ "$profile" != legacy-s3 ]]; then
  echo "Usage: $0 [dual|legacy-s3]" >&2
  exit 2
fi
cli="${ARDUINO_CLI:-arduino-cli}"
if [[ "$cli" == arduino-cli ]] && ! command -v "$cli" >/dev/null && [[ -x .tools/arduino-cli ]]; then
  cli=.tools/arduino-cli
fi
fqbn='esp32:esp32:esp32s3:FlashSize=16M,PartitionScheme=app3M_fat9M_16MB,PSRAM=opi,USBMode=hwcdc,CDCOnBoot=cdc'
"$cli" compile --fqbn "$fqbn" --output-dir build/esp32s3 esp32/rover_controller
