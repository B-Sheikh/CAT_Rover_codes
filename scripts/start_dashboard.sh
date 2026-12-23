#!/usr/bin/env bash
set -Eeuo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
CONFIG="${ROVER_CONFIG:-$ROOT_DIR/raspberry_pi/config.wheel-test.json}"
EXPECTED_USB_ID="${ROVER_WHEEL_USB_ID:-usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_0001-if00-port0}"
EXPECTED_USB="${ROVER_WHEEL_PORT:-/dev/serial/by-id/$EXPECTED_USB_ID}"
EXPLICIT_WHEEL_PORT="${ROVER_WHEEL_PORT:-}"
EFFORT="${ROVER_EFFORT:-200}"
TURN_EFFORT="${ROVER_TURN_EFFORT:-$EFFORT}"
auto_arm_args=()
if [[ "${ROVER_AUTO_ARM:-0}" == 1 ]]; then
  auto_arm_args+=(--auto-arm)
fi

log() { printf '[cat-rover-start] %s\n' "$*"; }

if [[ ! -r "$CONFIG" ]]; then
  log "Config not readable: $CONFIG"
  exit 1
fi

PYTHON="${ROVER_PYTHON:-}"
if [[ -z "$PYTHON" ]]; then
  for candidate in "$ROOT_DIR/.venv/bin/python" "$HOME/CAT_Rover_ESP32/.tools/venv/bin/python"; do
    if [[ -x "$candidate" ]]; then PYTHON="$candidate"; break; fi
  done
fi
if [[ -z "$PYTHON" ]]; then PYTHON="$(command -v python3 || true)"; fi
if [[ -z "$PYTHON" || ! -x "$PYTHON" ]]; then
  log 'No Python interpreter found; set ROVER_PYTHON.'
  exit 1
fi

# Let udev finish creating stable links during boot, but do not block dashboard
# startup if the controller is unplugged. keyboard_drive retries this path.
udevadm settle --timeout=5 2>/dev/null || true
wheel_port=''
if [[ -e "$EXPECTED_USB" ]]; then
  wheel_port="$EXPECTED_USB"
else
  if [[ -n "$EXPLICIT_WHEEL_PORT" ]]; then
    log "Configured role 1 USB path is absent: $EXPECTED_USB. Dashboard will retry this path."
    wheel_port="$EXPECTED_USB"
  else
    shopt -s nullglob
    cp2102_candidates=(/dev/serial/by-id/*CP2102*)
    shopt -u nullglob
    if (( ${#cp2102_candidates[@]} == 1 )); then
      wheel_port="${cp2102_candidates[0]}"
      log "Expected USB ID is absent; using the only CP2102 adapter: $wheel_port"
    elif (( ${#cp2102_candidates[@]} > 1 )); then
      log "Ambiguous CP2102 adapters (${#cp2102_candidates[@]}); refusing to guess the wheel port."
      wheel_port="$EXPECTED_USB"
    else
      log "Wheel USB not found at $EXPECTED_USB. Dashboard will start and retry this path."
      wheel_port="$EXPECTED_USB"
    fi
  fi
fi

if [[ -e "$wheel_port" ]]; then
  lidar_port="$("$PYTHON" - "$CONFIG" <<'PY'
import json, sys
try:
    print(json.load(open(sys.argv[1], encoding='utf-8')).get('lidar_port', ''))
except (OSError, ValueError, AttributeError):
    print('')
PY
)"
  if [[ -n "$lidar_port" && -e "$lidar_port" && "$(readlink -f "$wheel_port")" == "$(readlink -f "$lidar_port")" ]]; then
    log "Controller USB path resolves to the configured LiDAR device ($(readlink -f "$wheel_port")); leaving controller disconnected instead of opening one port for both roles."
    wheel_port=''
  fi
fi

if [[ -e "$wheel_port" ]]; then
  log "Wheel USB: $wheel_port -> $(readlink -f "$wheel_port")"
  if command -v udevadm >/dev/null 2>&1; then
    usb_properties="$(udevadm info --query=property --name="$wheel_port" 2>/dev/null || true)"
    model="$(printf '%s\n' "$usb_properties" | sed -n 's/^ID_MODEL=//p' | head -n 1)"
    serial="$(printf '%s\n' "$usb_properties" | sed -n 's/^ID_SERIAL=//p' | head -n 1)"
    [[ -z "$model" ]] || log "USB model: $model"
    [[ -z "$serial" ]] || log "USB serial: $serial"
  fi
else
  shopt -s nullglob
  visible_usb=(/dev/serial/by-id/*)
  shopt -u nullglob
  if (( ${#visible_usb[@]} == 0 )); then
    log 'No /dev/serial/by-id devices are present; check the ESP32 USB cable, power, and CP210x driver.'
  else
    log "Visible serial IDs: ${visible_usb[*]}"
  fi
fi

log "Starting disarmed dashboard at http://127.0.0.1:8080 (config: $CONFIG)"
cd "$ROOT_DIR"
exec "$PYTHON" -u "$ROOT_DIR/raspberry_pi/keyboard_drive.py" \
  --config "$CONFIG" --device "$wheel_port" \
  --effort "$EFFORT" --turn-effort "$TURN_EFFORT" --arc-steering \
  "${auto_arm_args[@]}"
