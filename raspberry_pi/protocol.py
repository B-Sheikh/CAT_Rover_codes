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
    implements_enabled: bool = False
    implements_armed: bool = False
    implement_limits: int = 0
    boom_output_pwm: int | None = None
    bucket_output_pwm: int | None = None
    controller_role: int = 0 # 0 legacy single board, 1 wheels, 2 excavator
    wheel_output_pwm: tuple | None = None # FL, RL, FR, RR peripheral settings
    front_enable_bits: int | None = None # FL R/L bits 0/1, FR R/L bits 2/3
    imu_yaw_rate_radps: float | None = None
    imu_valid: bool = False
    imu_age_ms: int | None = None
    hx711_raw: int | None = None
    hx711_valid: bool = False
    hx711_samples: int | None = None
    hx711_noise_raw: int | None = None
    hx711_age_ms: int | None = None


def signed_pwm(value):
    negative = value.startswith('-')
    magnitude = uint(value[1:] if negative else value)
    if magnitude > 255:
        raise ValueError('PWM readback outside +/-255')
    return -magnitude if negative else magnitude


def signed_integer(value, low, high, label):
    if not value or value in ('-', '+') or not value.lstrip('+-').isascii() or not value.lstrip('+-').isdecimal():
        raise ValueError(f'Invalid {label}')
    number=int(value)
    if not low<=number<=high:raise ValueError(f'{label} out of bounds')
    return number


def parse_telemetry(raw, now):
    p = unframe(raw)
    if len(p) not in (13, 16, 18, 19, 24, 27) or p[0] != 'T':
        raise ValueError('Unexpected telemetry format')
    if len(p)==27 and uint(p[18])!=1:
        raise ValueError('IMU fields require wheel-controller telemetry')
    if len(p)==24 and uint(p[18]) not in (1,2):
        raise ValueError('Extended dual-controller telemetry has an invalid role')
    n = [uint(s) for s in p[1:16]]
    if n[2] not in (0, 1, 2, 3) or n[3] > 31 or any(v > 2100 for v in n[8:12]):
        raise ValueError('Telemetry out of bounds')
    aux = (False, False, 0)
    if len(n) == 15:
        if n[12] > 1 or n[13] > 1 or n[14] > 3 or (n[13] and not n[12]):
            raise ValueError('Invalid excavator telemetry')
        aux = (bool(n[12]), bool(n[13]), n[14])
    outputs = (None, None)
    if len(p) >= 18:
        outputs = tuple(signed_pwm(s) for s in p[16:18])
    role = uint(p[18]) if len(p) >= 19 else 0
    if len(p) >= 19 and role not in (1, 2):
        raise ValueError('Invalid controller role')
    wheels = tuple(signed_pwm(s) for s in p[19:23]) if len(p) in (24,27) and role==1 else None
    enables = uint(p[23]) if len(p) in (24,27) and role==1 else None
    if enables is not None and enables > 15:
        raise ValueError('Invalid front enable bits')
    imu_rate=None;imu_valid=False;imu_age=None
    hx_raw=None;hx_valid=False;hx_samples=None;hx_noise=None;hx_age=None
    if len(p)==27:
        milli=signed_integer(p[24],-100000,100000,'gyro rate')
        valid=uint(p[25]);imu_age=uint(p[26])
        if valid>1 or imu_age>65535:raise ValueError('Invalid IMU telemetry')
        imu_rate=milli/1000.;imu_valid=bool(valid)
    elif len(p)==24 and role==2:
        hx_raw=signed_integer(p[19],-8388608,8388607,'HX711 raw value')
        hx_samples=uint(p[20]);hx_noise=uint(p[21]);hx_age=uint(p[22]);valid=uint(p[23])
        if hx_samples>65535 or hx_noise>16777215 or hx_age>65535 or valid>1:
            raise ValueError('Invalid HX711 telemetry')
        hx_valid=bool(valid)
    return Telemetry(*n[:4], tuple(n[4:8]), tuple(n[8:12]), now, *aux, *outputs,
                     role,wheels,enables,imu_rate,imu_valid,imu_age,
                     hx_raw,hx_valid,hx_samples,hx_noise,hx_age)


def delta32(new, old):
    return ((new - old + 0x80000000) & 0xffffffff) - 0x80000000


def command(packet, seq, left, right):
    # Speeds are integer millimetres per second.
    if any(type(v) is not int or abs(v) > 300 for v in (left, right)):
        raise ValueError('Command outside +/-300 mm/s')
    return frame(f'C,{packet.epoch},{seq & 0xffffffff},{packet.ms},{left},{right}')


def keyboard_command(packet, seq, left=0, right=0, boom=0, bucket=0, implements=False):
    # Open-loop PWM, deliberately separate from C speed commands for AUTO.
    if any(type(v) is not int or abs(v) > 255 for v in (left, right)):
        raise ValueError('Keyboard PWM outside +/-255')
    if type(implements) is not bool:
        raise ValueError('Excavator arm must be boolean')
    if type(boom) is not int or abs(boom) > 255 or type(bucket) is not int or abs(bucket) > 255:
        raise ValueError('Actuator PWM outside +/-255')
    if (boom or bucket) and not implements:
        raise ValueError('Arm excavator before commanding motion')
    payload = f'K,{packet.epoch},{seq & 0xffffffff},{packet.ms},{left},{right}'
    if implements:
        payload += f',{boom},{bucket},1'
    return frame(payload)
