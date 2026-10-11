"""CRC-16/CCITT-FALSE framed ASCII; no permissive numeric conversion."""
import binascii
from dataclasses import dataclass


def frame(payload):
    raw = payload.encode('ascii')
    return raw + f'*{binascii.crc_hqx(raw, 0xffff):04X}\n'.encode('ascii')


def unframe(raw):
    if len(raw) > 180 or not raw.endswith(b'\n'):
        raise ValueError('Invalid frame size/terminator')
    body, crc = raw.rstrip(b'\r\n').rsplit(b'*', 1)
    if len(crc) != 4 or any(c not in b'0123456789abcdefABCDEF' for c in crc):
        raise ValueError('Invalid CRC encoding')
    if binascii.crc_hqx(body, 0xffff) != int(crc, 16):
        raise ValueError('CRC mismatch')
    return body.decode('ascii').split(',')


def uint(s):
    if not s.isascii() or not s.isdecimal() or not 0 <= int(s) <= 0xffffffff:
        raise ValueError('Invalid uint32')
    return int(s)


@dataclass(frozen=True)
class Telemetry:
    ms: int
    epoch: int
    mode: int
    fault: int
    counts: tuple
    rc: tuple
    received: float


def parse_telemetry(raw, now):
    p = unframe(raw)
    if len(p) != 13 or p[0] != 'T':
        raise ValueError('Unexpected telemetry format')
    n = [uint(s) for s in p[1:]]
    if n[2] not in (0, 1, 2) or n[3] > 31 or any(v > 2100 for v in n[8:]):
        raise ValueError('Telemetry out of bounds')
    return Telemetry(*n[:4], tuple(n[4:8]), tuple(n[8:]), now)


def delta32(new, old):
    return ((new - old + 0x80000000) & 0xffffffff) - 0x80000000


def command(packet, seq, left, right):
    # Speeds are integer millimetres per second.
    if any(type(v) is not int or abs(v) > 300 for v in (left, right)):
        raise ValueError('Command outside +/-300 mm/s')
    return frame(f'C,{packet.epoch},{seq & 0xffffffff},{packet.ms},{left},{right}')
