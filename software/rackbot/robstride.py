"""Driver for RobStride EduLite 05 motors (private protocol, CAN 2.0 extended frames, 1 Mbit/s).

Written from the EL05 user manual (chapter 4). 29-bit identifier:
  bits 28-24 message type | bits 23-8 data | bits 7-0 target id
"""
import math
import struct
import time
from dataclasses import dataclass, field

T_GET_ID, T_MIT, T_FEEDBACK, T_ENABLE, T_STOP = 0, 1, 2, 3, 4
T_SET_ZERO, T_SET_ID, T_READ, T_WRITE, T_FAULT, T_SAVE = 6, 7, 17, 18, 21, 22

P_RANGE = 4 * math.pi      # feedback angle runs from -4 pi to 4 pi and then wraps
V_RANGE = 50.0             # rad/s
TQ_RANGE = 6.0             # N m

# parameter index -> struct format
PARAM = {
    'run_mode': (0x7005, 'B'), 'spd_ref': (0x700A, 'f'), 'limit_torque': (0x700B, 'f'), 'loc_ref': (0x7016, 'f'),
    'limit_spd': (0x7017, 'f'), 'limit_cur': (0x7018, 'f'), 'mech_pos': (0x7019, 'f'), 'mech_vel': (0x701B, 'f'),
    'vbus': (0x701C, 'f'), 'acc_rad': (0x7022, 'f'), 'can_timeout': (0x7028, 'I'),
}
INDEX_NAME = {i: (n, f) for n, (i, f) in PARAM.items()}
MODE_VELOCITY, MODE_POSITION = 2, 5        # 5 = CSP: the motor follows a stream of position targets

FAULTS = {16: 'undervoltage', 17: 'phase current fault', 18: 'too hot', 19: 'encoder fault', 20: 'overload', 21: 'not calibrated'}


def frame_id(kind, data16, target):
    return (kind & 0x1F) << 24 | (data16 & 0xFFFF) << 8 | (target & 0xFF)


def split_id(arb):
    return (arb >> 24) & 0x1F, (arb >> 8) & 0xFFFF, arb & 0xFF


def to_u16(x, rng):
    x = max(-rng, min(rng, x))
    return int(round((x + rng) * 65535 / (2 * rng)))


def from_u16(u, rng):
    return u * 2 * rng / 65535 - rng


@dataclass
class MotorState:
    pos: float = 0.0            # rad at the output shaft, all turns counted
    vel: float = 0.0            # rad/s
    torque: float = 0.0         # N m
    temp: float = 0.0           # Celsius
    running: bool = False
    faults: list = field(default_factory=list)
    stamp: float = -1e9         # time of the last answer
    synced: bool = False        # pos has been read once with all turns


class MotorBus:
    """Talks to all motors on one CAN bus. `bus` needs send(arbitration_id, data) and recv(timeout)."""

    def __init__(self, bus, ids, host=0xFD, clock=time.monotonic):
        self.bus, self.host, self.clock = bus, host, clock
        self.state = {i: MotorState() for i in ids}
        self.params = {}

    # -------------------------------------------------------------- sending
    def enable(self, i):
        self.bus.send(frame_id(T_ENABLE, self.host, i), bytes(8))

    def stop(self, i, clear_fault=False):
        self.bus.send(frame_id(T_STOP, self.host, i), bytes([1 if clear_fault else 0]) + bytes(7))

    def write(self, i, name, value):
        index, fmt = PARAM[name]
        raw = struct.pack('<' + fmt, int(value) if fmt != 'f' else float(value)).ljust(4, b'\0')
        self.bus.send(frame_id(T_WRITE, self.host, i), struct.pack('<HH', index, 0) + raw)

    def request(self, i, name):
        self.bus.send(frame_id(T_READ, self.host, i), struct.pack('<HHI', PARAM[name][0], 0, 0))

    def set_id(self, old, new):
        self.bus.send(frame_id(T_SET_ID, (new << 8) | self.host, old), bytes(8))

    def ping(self, i):
        self.bus.send(frame_id(T_GET_ID, self.host << 0, i), bytes(8))

    # -------------------------------------------------------------- receiving
    def poll(self, timeout=0.0):
        """Reads every waiting frame. Returns the number of frames handled."""
        n = 0
        while True:
            msg = self.bus.recv(timeout if n == 0 else 0.0)
            if msg is None:
                return n
            n += 1
            self._handle(*msg)

    def _handle(self, arb, data):
        kind, d16, target = split_id(arb)
        motor = d16 & 0xFF
        if kind == T_GET_ID and target == 0xFE:
            self.params[(motor, 'id')] = data.hex()
            return
        st = self.state.get(motor)
        if st is None or target != self.host:
            return
        if kind == T_FEEDBACK and len(data) == 8:
            p, v, t, temp = struct.unpack('>HHHH', data)
            raw = from_u16(p, P_RANGE)
            if st.synced:                              # continue counting turns across the +-4 pi wrap
                raw += 2 * P_RANGE * round((st.pos - raw) / (2 * P_RANGE))
            st.pos, st.vel, st.torque, st.temp = raw, from_u16(v, V_RANGE), from_u16(t, TQ_RANGE), temp / 10.0
            st.faults = [name for bit, name in FAULTS.items() if arb >> bit & 1]
            st.running = (arb >> 22 & 3) == 2
            st.stamp = self.clock()
        elif kind == T_READ and len(data) == 8 and not (d16 >> 8):
            index, = struct.unpack('<H', data[:2])
            if index in INDEX_NAME:
                name, fmt = INDEX_NAME[index]
                value, = struct.unpack('<' + fmt, data[4:4 + struct.calcsize(fmt)])
                self.params[(motor, name)] = value
                if name == 'mech_pos':
                    if st.synced and abs(value - st.pos) > 3.0:
                        st.faults = ['turn counter jumped, update the motor firmware']
                    st.pos, st.synced = value, True
                st.stamp = self.clock()
        elif kind == T_FAULT:
            value, = struct.unpack('<I', data[:4])
            if value:
                st.faults = ['fault 0x%X' % value]

    def read(self, i, name, sleep=time.sleep, timeout=0.3):
        """Reads one parameter and waits for the answer. Returns None when the motor is silent."""
        self.params.pop((i, name), None)
        end = self.clock() + timeout
        while self.clock() < end:
            self.request(i, name)
            for _ in range(5):
                sleep(0.004)
                self.poll()
                if (i, name) in self.params:
                    return self.params[(i, name)]
        return None


class SocketCan:
    """Thin wrapper around python-can."""

    def __init__(self, channel='can0'):
        import can
        self.can = can
        self.bus = can.Bus(interface='socketcan', channel=channel)

    def send(self, arb, data):
        self.bus.send(self.can.Message(arbitration_id=arb, data=data, is_extended_id=True), timeout=0.05)

    def recv(self, timeout):
        m = self.bus.recv(timeout)
        if m is None:
            return None
        if not m.is_extended_id or m.is_error_frame:
            return (0x1FFFFFFF, b'')
        return m.arbitration_id, bytes(m.data)

    def close(self):
        self.bus.shutdown()
