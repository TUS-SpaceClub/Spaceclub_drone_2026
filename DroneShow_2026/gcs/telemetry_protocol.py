"""BLE v1: <=20-byte notifications; 8-byte header + <=12-byte payload.

Header: magic A7, version 1, sequence uint16 LE, part, count, CRC16 LE.
CRC16-CCITT-FALSE covers the complete ASCII CSV snapshot. Missing, corrupt,
duplicate/conflicting, oversized and timed-out frames never reach the GUI.
"""
import binascii
import math
import struct
import time
from dataclasses import dataclass

HEADER = struct.Struct('<BBHBBH')
IDLE_STATES = {0, 7, 8}
STATE_NAMES = ('IDLE', 'WAIT_GUIDED', 'BENCH', 'ENTRY_HOLD', 'CIRCLE',
               'VERIFY_RETURN', 'WAIT_ALT_HOLD', 'COMPLETE', 'ABORTED', 'RETURN_FAILED')


class Reassembler:
    def __init__(self):
        self.reset()

    def reset(self):
        self.key = None
        self.parts = {}
        self.started = 0.0
        self.finished = False

    def feed(self, packet, now=None):
        now = time.monotonic() if now is None else now
        if not 9 <= len(packet) <= 20:
            return None
        magic, version, seq, index, count, crc = HEADER.unpack_from(packet)
        if magic != 0xA7 or version != 1 or not 1 <= count <= 43 or index >= count:
            return None
        if index < count - 1 and len(packet) != 20:
            return None
        key = seq, count, crc
        if self.key is not None and self.key != key:
            advance = (seq - self.key[0]) & 0xFFFF
            if advance == 0 or advance >= 0x8000:
                return None
        if self.key == key and now - self.started > 1.0:
            self.finished = True
            return None
        if self.key != key:
            self.key, self.parts, self.started, self.finished = key, {}, now, False
        if self.finished:
            return None
        payload = bytes(packet[8:])
        if index in self.parts and self.parts[index] != payload:
            self.finished = True
            return None
        self.parts[index] = payload
        if len(self.parts) != count:
            return None
        self.finished = True
        data = b''.join(self.parts[i] for i in range(count))
        if len(data) > 511 or binascii.crc_hqx(data, 0xFFFF) != crc:
            return None
        try:
            return parse_snapshot(data.decode('ascii'))
        except (ValueError, UnicodeError):
            return None


@dataclass(frozen=True)
class Snapshot:
    time_ms: int
    roll: float
    pitch: float
    yaw: float
    x: float
    y: float
    local_alt: float
    state: int
    armed: int
    mode: str
    failsafe: int
    flow: int
    reason: str
    agl: float
    fc_fresh: int
    rc_fresh: int
    sensors_ready: int
    pattern: str
    event: str
    run_id: int
    target_x: float
    target_y: float
    target_alt: float
    leg: int
    completed_legs: int
    command_id: int
    command_result: str


def parse_snapshot(text):
    fields = text.split(',')
    if len(fields) != 27:
        raise ValueError('Expected 27 fields')
    integers = {0, 7, 8, 10, 11, 14, 15, 16, 19, 23, 24, 25}
    floats = {1, 2, 3, 4, 5, 6, 13, 20, 21, 22}
    values = [int(v) if i in integers else float(v) if i in floats else v
              for i, v in enumerate(fields)]
    if any(not math.isfinite(values[i]) for i in floats):
        raise ValueError('Nonfinite telemetry')
    if any(values[i] not in (0, 1) for i in (8, 10, 14, 15, 16)):
        raise ValueError('Invalid flags')
    if not 0 <= values[7] < len(STATE_NAMES) or values[17] not in ('CIRCLE', 'FIGURE8'):
        raise ValueError('Invalid state/pattern')
    if not 0 <= values[11] <= 255 or values[23] not in (0, 1) or not 0 <= values[24] <= 2:
        raise ValueError('Invalid flow/leg')
    if any(values[i] < 0 for i in (0, 19, 25)):
        raise ValueError('Invalid timestamp/id')
    return Snapshot(*values)
