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
    front_enable_bits: int | None = None # 5: fronts on a Cytron PWM/DIR board (MDD10A); 0/3/12/15: old BTS7960 firmware
    imu_yaw_rate_radps: float | None = None
    imu_valid: bool = False
    imu_age_ms: int | None = None
    pan_servo_pulse_us: int | None = None


def signed_pwm(value):
    negative = value.startswith('-')
    magnitude = uint(value[1:] if negative else value)
    if magnitude > 255:
        raise ValueError('PWM readback outside +/-255')
    return -magnitude if negative else magnitude


def parse_telemetry(raw, now):
    p = unframe(raw)
    if len(p) not in (13, 16, 18, 19, 22, 23, 24) or p[0] != 'T':
        raise ValueError('Unexpected telemetry format')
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
    wheels = tuple(signed_pwm(s) for s in p[19:23]) if len(p)==24 else None
    enables = uint(p[23]) if len(p)==24 else None
    if enables is not None and enables > 15:
        raise ValueError('Invalid front enable bits')
    imu_rate=None;imu_valid=False;imu_age=None;pan_pulse=None
    if len(p) in (22, 23):
        if role!=2:
            raise ValueError('This IMU telemetry extension is assigned to controller role 2')
        milli=int(p[19])
        valid=uint(p[20]);imu_age=uint(p[21])
        if not -100000<=milli<=100000 or valid>1 or imu_age>65535:
            raise ValueError('Invalid IMU telemetry')
        imu_rate=milli/1000.;imu_valid=bool(valid)
        if len(p)==23:
            pan_pulse=uint(p[22])
            if pan_pulse!=0 and not 400<=pan_pulse<=2600:
                raise ValueError('Pan servo pulse out of bounds')
    return Telemetry(*n[:4], tuple(n[4:8]), tuple(n[8:12]), now, *aux, *outputs,
                     role, wheels, enables, imu_rate, imu_valid, imu_age, pan_pulse)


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


def pan_servo_command(packet, seq, pulse_us=0):
    """Command the role-2 camera pan servo pulse width in microseconds (0 = disable)."""
    if type(pulse_us) is not int or (pulse_us != 0 and not 400 <= pulse_us <= 2600):
        raise ValueError('Pan servo pulse must be 0 or 400..2600 us')
    return frame(f'P,{packet.epoch},{seq & 0xffffffff},{packet.ms},{pulse_us}')
