#!/usr/bin/env bash
# Flash both boards, or one: turn motor power OFF and stop the dashboard first.
set -euo pipefail
cd "$(dirname "$0")/.."
if [[ $# != 2 ]]; then
  echo "Usage: $0 WHEEL_USB_PORT EXCAVATOR_USB_PORT" >&2
  echo "       $0 wheel|excavator USB_PORT" >&2
  exit 2
fi
case "$1" in
  wheel|excavator) roles=("$1"); ports=("$2") ;;
  *) roles=(wheel excavator); ports=("$1" "$2") ;;
esac
for port in "${ports[@]}"; do
  if [[ ! -e "$port" ]]; then
    echo "No USB device at $port. Connect the ESP32 and supply its actual path." >&2
    exit 2
  fi
done
if (( ${#ports[@]} == 2 )) && [[ "${ports[0]}" -ef "${ports[1]}" ]]; then
  echo 'Wheel and excavator ports must refer to different devices.' >&2
  exit 2
fi
./scripts/build_dual_firmware.sh
cli="${ARDUINO_CLI:-arduino-cli}"
if [[ "$cli" == arduino-cli ]] && ! command -v "$cli" >/dev/null && [[ -x .tools/arduino-cli ]]; then
  cli=.tools/arduino-cli
fi
for i in "${!roles[@]}"; do
  "$cli" upload --fqbn 'esp32:esp32:esp32:FlashSize=4M,PartitionScheme=default' \
    --port "${ports[$i]}" --input-dir "build/${roles[$i]}" "esp32/${roles[$i]}_controller"
done
