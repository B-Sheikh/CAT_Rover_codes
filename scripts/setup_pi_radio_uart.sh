#!/usr/bin/env bash
set -euo pipefail
if [ "$(id -u)" -ne 0 ]; then
  echo 'Run: sudo bash scripts/setup_pi_radio_uart.sh' >&2
  exit 1
fi
python3 - <<'PY'
from pathlib import Path
model=Path('/proc/device-tree/model').read_text()
if 'Raspberry Pi 5' not in model:
    raise SystemExit('This setup is for Raspberry Pi 5 only')
config=Path('/boot/firmware/config.txt')
cmdline=Path('/boot/firmware/cmdline.txt')
for p in (config,cmdline):
    backup=p.with_suffix(p.suffix+'.before-pi-radio')
    if not backup.exists():backup.write_bytes(p.read_bytes())
s=config.read_text()
if 'dtoverlay=uart0-pi5' not in s:
    config.write_text(s+'\n[pi5]\n# FlySky iBUS header UART: GPIO15 RX, physical pin 10\ndtoverlay=uart0-pi5\n[all]\n')
parts=cmdline.read_text().split()
cmdline.write_text(' '.join(x for x in parts if not x.startswith(('console=serial0,','console=ttyAMA0,')))+'\n')
PY
systemctl disable --now serial-getty@ttyAMA0.service || true
echo 'UART configured. Reboot the Pi, then start cat-rover-radio.service as your normal user.'
