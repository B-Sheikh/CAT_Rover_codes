"""Identify USB serial devices by what they say, not by which socket they use.

Both ESP32 boards and the LiDAR use identical CP2102 adapters with the same
serial number. Role-tagged telemetry separates the boards; only ports that stay
silent are asked for an RPLIDAR identity. No motor command is ever sent.
"""
from concurrent.futures import ThreadPoolExecutor
import os
from pathlib import Path
import time

from protocol import parse_telemetry

LIDAR_REPLY = b'\xa5\x5a\x14\x00\x00\x00\x04'
KEYS = {'wheels': 'controller_port', 'excavator': 'excavator_port', 'lidar': 'lidar_port'}

_known_lidar = {}


def _plugged(port):
    """Changes whenever the device is unplugged and plugged in again."""
    try:
        return os.path.realpath(port), os.stat(port).st_ino
    except OSError:
        return None


def forget_lidar():
    _known_lidar.clear()


def serial_ports(folder='/dev/serial/by-path'):
    """One stable name per physical port."""
    ports = {}
    for path in sorted(Path(folder).glob('*'), key=lambda p: ('usbv' in p.name, p.name)):
        ports.setdefault(os.path.realpath(path), str(path))
    return list(ports.values())


def identify(port, listen_s=3., factory=None):
    """Return wheels, excavator, lidar, busy or unknown."""
    if factory is None:
        import serial
        factory = serial.Serial
    try:
        device = factory(port, 115200, timeout=.05, write_timeout=.2, exclusive=True)
    except (OSError, ValueError):
        return 'busy'
    try:
        data, deadline = b'', time.monotonic() + listen_s
        while time.monotonic() < deadline:
            data += device.read(max(1, min(device.in_waiting, 1024)))
            *lines, data = data.split(b'\n')
            for line in lines:
                try:
                    role = parse_telemetry(line + b'\n', 0.).controller_role
                except (ValueError, UnicodeError):
                    continue
                if role in (1, 2):
                    return ('wheels', 'excavator')[role - 1]
            data = data[-4096:]
        if data:
            return 'unknown'
        device.write(b'\xa5\x25')
        time.sleep(.05)
        device.reset_input_buffer()
        device.write(b'\xa5\x50')
        reply, deadline = b'', time.monotonic() + .6
        while time.monotonic() < deadline:
            reply += device.read(max(1, min(device.in_waiting, 256)))
            if LIDAR_REPLY in reply:
                return 'lidar'
        return 'unknown'
    except OSError:
        return 'unknown'
    finally:
        device.close()


def detect(ports=None, identify_port=identify):
    """Map each role to its port. Two boards with one role are left out as ambiguous."""
    ports = serial_ports() if ports is None else ports
    if not ports:
        return {}
    with ThreadPoolExecutor(len(ports)) as pool:
        # Opening the LiDAR port toggles its motor and breaks a running scan, so
        # a LiDAR is identified once and then left alone until it is unplugged.
        roles = list(pool.map(lambda port: 'lidar' if port in _known_lidar and _known_lidar[port] == _plugged(port)
                              else identify_port(port), ports))
    for port, role in zip(ports, roles):
        if role == 'lidar' and _plugged(port):
            _known_lidar[port] = _plugged(port)
    return {role: ports[roles.index(role)] for role in KEYS if roles.count(role) == 1}


def apply_ports(config, found):
    """Use detected ports; keep a configured one only if no other role was found there."""
    taken = {os.path.realpath(port) for port in found.values()}
    result = dict(config)
    for role, key in KEYS.items():
        if role in found:
            result[key] = found[role]
        elif os.path.realpath(result.get(key) or '') in taken:
            result[key] = f'/dev/not-connected-{role}'
    return result


if __name__ == '__main__':
    for name in serial_ports():
        print(f'{identify(name):10} {os.path.realpath(name):14} {name}')
