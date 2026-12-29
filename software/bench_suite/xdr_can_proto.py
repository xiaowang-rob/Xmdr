"""Classic XDr CAN codec. Invalid frames/commands raise ValueError."""
import math
import struct
from dataclasses import dataclass
from enum import IntEnum


class XdrMode(IntEnum):
    NONE, POSITION, VELOCITY, CURRENT, TORQUE, MIT, OPEN_ANGLE, OPEN_SPEED = range(8)


class XdrAction(IntEnum):
    ENABLE, TARGET, RELEASE, QUERY, READ_PARAM, READ_DATA = range(6)


class XdrReply(IntEnum):
    ACK, NACK, STATUS, VALUE = range(4)


@dataclass
class XdrCommand:
    node: int
    mode: XdrMode = XdrMode.NONE
    position_rad: float = 0
    velocity_rad_s: float = 0
    current_a: float = 0
    torque_nm: float = 0
    kp: float = 0
    kd: float = 0
    duty_percent: float = 0
    index: int = 0


@dataclass(frozen=True)
class XdrCanFrame:
    id: int
    data: bytes = b""

    @property
    def len(self):
        return len(self.data)


@dataclass(frozen=True)
class XdrFeedback:
    node: int
    code: int
    kind: XdrReply
    position_rad: float = 0
    velocity_rad_s: float = 0
    iq_a: float = 0
    position_valid: bool = False
    velocity_valid: bool = False
    iq_valid: bool = False
    fault: int = 0
    index: int = 0
    value: bytes = b""

    @property
    def size(self):
        return len(self.value)


_MODES = (None, (5, 0, 6), (4, 0, 5), (3, 0, 4), (3, 1, 4),
          (6, 0, 3), (2, 0, 7), (2, 1, 7))


def _code(mode, action):
    action = XdrAction(action)
    if action >= XdrAction.RELEASE:
        return (1, 13, 10, 11)[action - 2]
    if not mode:
        raise ValueError("missing mode")
    return _MODES[XdrMode(mode)][2] if action == XdrAction.TARGET else 2


def _float(x):
    try:
        v = struct.unpack("<f", struct.pack("<f", x))[0]
    except (OverflowError, struct.error) as exc:
        raise ValueError(x) from exc
    if not math.isfinite(v):
        raise ValueError(x)
    return v


def _fixed(x, exp, n, signed=True):
    raw = _float(x) * (1 << exp)
    bound = 1 << (8*n - int(signed))
    if not (-bound if signed else 0) <= raw <= bound - 1:
        raise ValueError("fixed point overflow")
    rounded = math.trunc(raw + math.copysign(.5, raw))
    return rounded.to_bytes(n, "little", signed=signed)


def pack_frame(cmd, action):
    if not 0 <= cmd.node <= 15:
        raise ValueError("node")
    mode = cmd.mode
    code = _code(mode, action)
    data = b""
    if code in (10, 11):
        data = bytes([cmd.index])
    elif code == 2:
        data = bytes(_MODES[mode][:2])
        if mode == XdrMode.MIT:
            for exp in range(16, -1, -1):
                try:
                    gains = b"".join(_fixed(x, exp, 3, False) for x in (cmd.kp, cmd.kd))
                except ValueError:
                    continue
                data = bytes([6, exp]) + gains
                break
            else:
                raise ValueError("MIT gains")
    elif code == 3:
        data = (_fixed(cmd.position_rad, 18, 3) + b"\x8a"
                + _fixed(cmd.velocity_rad_s, 6, 2) + _fixed(cmd.torque_nm, 8, 2))
    elif 4 <= code <= 7:
        x = (None, cmd.position_rad, cmd.velocity_rad_s, cmd.current_a,
             cmd.torque_nm, None, cmd.position_rad, cmd.velocity_rad_s)[mode]
        if code == 7:
            duty = _float(cmd.duty_percent)
            if not 0 <= duty <= 100:
                raise ValueError("duty")
            data = struct.pack("<H", int(_float(duty * 256 + .5)))
        data += struct.pack("<f", _float(x))
    return XdrCanFrame(code << 5 | cmd.node, data)


def unpack_frame(frame):
    ident, d = frame.id, frame.data
    if not 0 <= ident <= 0x7ff or not ident & 16 or len(d) > 8:
        raise ValueError("invalid reply header")
    node, code = ident & 15, ident >> 5
    if code in (10, 11):
        off = int(code == 10)
        if off and d == b"\x9e":
            return XdrFeedback(node, code, XdrReply.NACK)
        if off < len(d) <= off + 4:
            return XdrFeedback(node, code, XdrReply.VALUE, index=d[0] if off else 0,
                               value=bytes(d[off:]))
    elif code in (1, 2, 3, 4, 5, 6, 7, 13):
        if d in (b"\x91", b"\x9e"):
            return XdrFeedback(node, code, XdrReply(d[0] == 0x9e))
        if code >= 3 and len(d) == 8:
            p = int.from_bytes(d[:3], "little", signed=True)
            v, i, fault = struct.unpack("<hhB", d[3:])
            valid = (p != -8388608, v != -32768, i != -32768)
            values = [_float(x * _float(scale)) if ok else 0
                      for x, scale, ok in zip((p, v, i), (.001, .1, .002), valid)]
            return XdrFeedback(node, code, XdrReply.STATUS, *values, *valid, fault)
    raise ValueError("invalid reply layout")


def matches(feedback, cmd, action):
    try:
        code = _code(cmd.mode, action)
    except ValueError:
        return False
    return (feedback.node == cmd.node and feedback.code == code and
            (code != 10 or feedback.kind != XdrReply.VALUE or feedback.index == cmd.index))
