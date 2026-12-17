#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
cli="${ARDUINO_CLI:-}"
if [[ -z "$cli" ]]; then
  if command -v arduino-cli >/dev/null 2>&1; then
    cli="$(command -v arduino-cli)"
  elif [[ -x .tools/arduino-cli ]]; then
    cli=.tools/arduino-cli
  else
    echo "arduino-cli not found; install it or set ARDUINO_CLI" >&2
    exit 127
  fi
fi
for role in wheel excavator; do
  "$cli" compile --fqbn 'esp32:esp32:esp32:FlashSize=4M,PartitionScheme=default' \
    --output-dir "build/$role" "esp32/${role}_controller"
done
