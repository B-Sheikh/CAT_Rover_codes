#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
cli="${ARDUINO_CLI:-arduino-cli}"
if [[ "$cli" == arduino-cli ]] && ! command -v "$cli" >/dev/null && [[ -x .tools/arduino-cli ]]; then
  cli=.tools/arduino-cli
fi
if ! command -v "$cli" >/dev/null 2>&1 && [[ ! -x "$cli" ]]; then
  echo 'arduino-cli not found; install it or set ARDUINO_CLI.' >&2
  exit 127
fi
for role in wheel excavator; do
  "$cli" compile --fqbn 'esp32:esp32:esp32:FlashSize=4M,PartitionScheme=default' \
    --output-dir "build/$role" "esp32/${role}_controller"
done
