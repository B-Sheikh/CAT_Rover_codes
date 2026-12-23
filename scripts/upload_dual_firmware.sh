#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
if [[ $# != 2 ]]; then
  echo "Usage: $0 WHEEL_USB_PORT EXCAVATOR_USB_PORT" >&2
  exit 2
fi
wheel_port="$1"
excavator_port="$2"
if [[ ! -e "$wheel_port" || ! -e "$excavator_port" ]]; then
  echo 'Connect both ESP32 boards and supply their actual USB device paths.' >&2
  exit 2
fi
if [[ "$wheel_port" -ef "$excavator_port" ]]; then
  echo 'Wheel and excavator ports must refer to different devices.' >&2
  exit 2
fi
./scripts/build_dual_firmware.sh
cli="${ARDUINO_CLI:-arduino-cli}"
if [[ "$cli" == arduino-cli ]] && ! command -v "$cli" >/dev/null && [[ -x .tools/arduino-cli ]]; then
  cli=.tools/arduino-cli
fi
if ! command -v "$cli" >/dev/null 2>&1 && [[ ! -x "$cli" ]]; then
  echo 'arduino-cli not found; install it or set ARDUINO_CLI.' >&2
  exit 127
fi
"$cli" upload --fqbn 'esp32:esp32:esp32:FlashSize=4M,PartitionScheme=default' \
  --port "$wheel_port" --input-dir build/wheel esp32/wheel_controller
"$cli" upload --fqbn 'esp32:esp32:esp32:FlashSize=4M,PartitionScheme=default' \
  --port "$excavator_port" --input-dir build/excavator esp32/excavator_controller
