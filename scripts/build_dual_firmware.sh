#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
cli="${ARDUINO_CLI:-.tools/arduino-cli}"
for role in wheel excavator; do
  "$cli" compile --fqbn 'esp32:esp32:esp32:FlashSize=4M,PartitionScheme=default' \
    --output-dir "build/$role" "esp32/${role}_controller"
done
