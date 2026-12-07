"""The one owner of the shared RS-485 bus of the lift, the conveyors and the draw-wire sensor (task 2026-12-07
section 6; user decisions 7 "升降和传送带都是用485接口", 8 "位置反馈用拉线传感器", 12 "升降、输送带、拉线传感器都在同一条
总线上，是当前工程的上位机在控制").

Modbus RTU master on one serial port, opened exclusively (as vacuum.opener: an existing opener is refused, never
shared); every transaction goes through one worker thread in order, so draw-wire polling and lift requests never
interleave on the wire. Nothing here guesses a register: the Kinco iSMK addresses known from its English manual
(L012026) are listed with that basis and must still be verified with Kinco Servo+ on the real drive; every other
object (6060, 607A, 6081, 6083/6084, ...) and the whole draw-wire register table come from the configuration with
their basis, and a missing one refuses (fail closed). No conveyor command exists (AGENTS: conveyor commands stay
excluded). Lift commands are frames only: the configuration check refuses lift_interface AVAILABLE until the field
adapter is reviewed, and the execution cycle refuses every plan A result (transverse_sync / cycle.py).
"""
from __future__ import annotations

from dataclasses import dataclass
import queue
import struct
import threading
import time

BAUDRATES = (9600, 19200, 38400, 115200)
DEVICE_KINDS = ('KINCO_ISMK_LIFT', 'OID_DRAW_WIRE', 'CONVEYOR', 'OTHER')
# Kinco iSMK English user manual (Anaheim edition L012026), Modbus address table: only these four are given there
# explicitly; verify each with Kinco Servo+ on the real drive before any write (task 6.1).
KINCO_KNOWN = {'6040.00': 0x3100, '6041.00': 0x3200, '2601.00': 0x1F00, '2602.00': 0x2000}
KINCO_KNOWN_BASIS = 'Kinco iSMK English user manual L012026 Modbus mapping table; to be verified with Kinco Servo+ on the drive'
# Objects a position move needs that the manual's table does not give explicitly: configuration only.
KINCO_MOVE_OBJECTS = ('6060.00', '607A.00', '6081.00', '6083.00', '6084.00')
# Controlword sequences of the manual (task 6.1): enable, absolute move trigger, fault reset.
CONTROL_ENABLE = (0x06, 0x0F)
CONTROL_ABSOLUTE = (0x2F, 0x3F)
CONTROL_FAULT_RESET = 0x86


def crc16(data: bytes) -> int:
    crc = 0xFFFF
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = (crc >> 1) ^ 0xA001 if crc & 1 else crc >> 1
    return crc


def _frame(body: bytes) -> bytes:
    return body + struct.pack('<H', crc16(body))


def _station(s):
    if type(s) is not int or not 1 <= s <= 247:
        raise ValueError('RS485_STATION_INVALID: 1..247')
    return s


def _register(a):
    if type(a) is not int or not 0 <= a <= 0xFFFF:
        raise ValueError('RS485_REGISTER_INVALID')
    return a


def read_holding_request(station, address, count):
    if type(count) is not int or not 1 <= count <= 125:
        raise ValueError('RS485_COUNT_INVALID')
    return _frame(struct.pack('>BBHH', _station(station), 0x03, _register(address), count))


def write_single_request(station, address, value):
    if type(value) is not int or not 0 <= value <= 0xFFFF:
        raise ValueError('RS485_VALUE_INVALID')
    return _frame(struct.pack('>BBHH', _station(station), 0x06, _register(address), value))


def write_multiple_request(station, address, values):
    values = list(values)
    if not 1 <= len(values) <= 123 or any(type(v) is not int or not 0 <= v <= 0xFFFF for v in values):
        raise ValueError('RS485_VALUES_INVALID')
    body = struct.pack('>BBHHB', _station(station), 0x10, _register(address), len(values), 2 * len(values))
    return _frame(body + b''.join(struct.pack('>H', v) for v in values))


def expected_length(request: bytes, head: bytes) -> int:
    """Total response length from the request and the first 3 response bytes."""
    if len(head) >= 2 and head[1] & 0x80:
        return 5
    if request[1] == 0x03:
        return 5 + head[2] if len(head) >= 3 else 3
    return 8


def parse_response(request: bytes, response: bytes):
    """Registers (0x03) or the echoed (address, value / count) for 0x06 / 0x10; raises on any mismatch."""
    if len(response) < 5 or struct.unpack('<H', response[-2:])[0] != crc16(response[:-2]):
        raise ValueError('RS485_CRC_OR_LENGTH_INVALID')
    if response[0] != request[0]:
        raise ValueError('RS485_STATION_MISMATCH')
    if response[1] == request[1] | 0x80:
        raise ValueError('RS485_EXCEPTION:%d' % response[2])
    if response[1] != request[1]:
        raise ValueError('RS485_FUNCTION_MISMATCH')
    if request[1] == 0x03:
        count = struct.unpack('>H', request[4:6])[0]
        if response[2] != 2 * count or len(response) != 5 + 2 * count:
            raise ValueError('RS485_BYTE_COUNT_MISMATCH')
        return list(struct.unpack('>%dH' % count, response[3:3 + 2 * count]))
    if response[:6] != request[:6]:
        raise ValueError('RS485_ECHO_MISMATCH')
    return struct.unpack('>HH', response[2:6])


def bus_config(c):
    """Validated ``rs485_bus`` section (no defaults; every value with its basis)."""
    if not isinstance(c, dict):
        raise ValueError('RS485_BUS_CONFIG_REQUIRED')
    for key in ('port', 'baudrate', 'response_timeout_s'):
        if key not in c or not isinstance(c.get(key + '_basis'), str) or not c[key + '_basis'].strip():
            raise ValueError('RS485_BUS_BASIS_REQUIRED:' + key)
    if not isinstance(c['port'], str) or not c['port'].startswith('/dev/'):
        raise ValueError('RS485_BUS_PORT_INVALID')
    if c['baudrate'] not in BAUDRATES:
        raise ValueError('RS485_BUS_BAUDRATE: one of %s, the same for every device (task 6.3)' % (BAUDRATES,))
    t = c['response_timeout_s']
    if type(t) not in (int, float) or not 0 < t <= 2:
        raise ValueError('RS485_BUS_RESPONSE_TIMEOUT_INVALID')
    devices = c.get('devices')
    if not isinstance(devices, list) or not devices:
        raise ValueError('RS485_BUS_DEVICES_REQUIRED')
    seen = {}
    for d in devices:
        if (not isinstance(d, dict) or d.get('kind') not in DEVICE_KINDS or not isinstance(d.get('name'), str)
                or not isinstance(d.get('basis'), str) or not d['basis'].strip()):
            raise ValueError('RS485_BUS_DEVICE_INVALID:' + str(d)[:200])
        s = _station(d.get('station'))
        if s in seen:
            # Kinco and OID both leave the factory at station 1 (task 6.3): they must be changed first.
            raise ValueError('RS485_BUS_STATION_CONFLICT:%d:%s,%s' % (s, seen[s], d['name']))
        seen[s] = d['name']
    return dict(c, devices=[dict(d) for d in devices])


def opener(path, baudrate):
    """Exclusive open (vacuum.opener's rule): an existing opener is refused, never shared."""
    import serial
    import subprocess
    used = subprocess.run(['fuser', str(path)], capture_output=True, timeout=2)
    if used.returncode == 0 and used.stdout.strip():
        raise RuntimeError('RS485_PORT_IN_USE_CLOSE_THE_OTHER_PROGRAM_FIRST')
    port = serial.Serial(port=None, baudrate=baudrate, bytesize=8, parity='N', stopbits=1, timeout=.01, write_timeout=.1,
                         exclusive=True)
    port.port = path; port.open()
    return port


class BusOwner:
    """Serialised Modbus RTU transactions on one exclusively opened port (one worker thread, FIFO)."""

    def __init__(self, config, open_port=opener, clock=time.monotonic):
        self.config = bus_config(config); self.open_port = open_port; self.clock = clock
        self.port = None; self.jobs = queue.Queue(); self.thread = None; self.closed = False
        # 3.5 character times of silence between frames (11 bits per character, 1.75 ms floor above 19200 baud).
        self.gap_s = max(3.5 * 11 / self.config['baudrate'], 0.00175)
        self.log = []

    def start(self):
        if self.thread is not None:
            raise RuntimeError('RS485_BUS_ALREADY_STARTED')
        self.port = self.open_port(self.config['port'], self.config['baudrate'])
        self.thread = threading.Thread(target=self._run, daemon=True, name='rs485-bus'); self.thread.start()
        return self

    def close(self):
        self.closed = True; self.jobs.put(None)
        if self.thread is not None:
            self.thread.join(2.)
        if self.port is not None:
            self.port.close()

    def _run(self):
        while True:
            job = self.jobs.get()
            if job is None:
                return
            request, done = job
            try:
                done['response'] = self._transact(request)
            except BaseException as e:
                done['error'] = e
            done['event'].set()
            time.sleep(self.gap_s)

    def _transact(self, request):
        port = self.port
        port.reset_input_buffer(); port.write(request); port.flush()
        deadline = self.clock() + self.config['response_timeout_s']; data = b''
        while self.clock() < deadline:
            data += port.read(max(1, expected_length(request, data) - len(data)))
            if len(data) >= 3 and len(data) >= expected_length(request, data):
                break
        else:
            raise TimeoutError('RS485_RESPONSE_TIMEOUT')
        self.log.append(dict(request=request.hex(), response=data.hex(), received_monotonic_ns=time.monotonic_ns()))
        del self.log[:-200]
        return data

    def transact(self, request, timeout=None):
        if self.closed or self.thread is None:
            raise RuntimeError('RS485_BUS_NOT_RUNNING')
        done = dict(event=threading.Event()); self.jobs.put((request, done))
        if not done['event'].wait(timeout or (self.config['response_timeout_s'] + 1.)):
            raise TimeoutError('RS485_QUEUE_TIMEOUT')
        if 'error' in done:
            raise done['error']
        return parse_response(request, done['response']), done['response']

    def read_holding(self, station, address, count):
        return self.transact(read_holding_request(station, address, count))

    def write_single(self, station, address, value):
        return self.transact(write_single_request(station, address, value))


def device(config, kind):
    rows = [d for d in config['devices'] if d['kind'] == kind]
    if len(rows) != 1:
        raise ValueError('RS485_BUS_DEVICE_NOT_UNIQUE:' + kind)
    return rows[0]


@dataclass(frozen=True)
class DrawWireMap:
    position_address: int
    position_count: int
    word_order: str
    metres_per_count: float
    basis: str


def draw_wire_map(c):
    """The draw-wire register table from the manufacturer's RS485 manual (task 6.1b); absent -> refused."""
    m = (c or {}).get('register_map')
    if not isinstance(m, dict):
        raise ValueError('DRAW_WIRE_REGISTER_TABLE_REQUIRED: 欧艾迪"拉绳位移传感器使用手册（RS485 通讯）"的寄存器表还没有（任务书 U2）')
    if (type(m.get('position_address')) is not int or m.get('position_count') not in (1, 2) or m.get('word_order') not in ('HIGH_FIRST', 'LOW_FIRST')
            or type(m.get('metres_per_count')) not in (int, float) or not m['metres_per_count'] > 0
            or not isinstance(m.get('basis'), str) or not m['basis'].strip()):
        raise ValueError('DRAW_WIRE_REGISTER_TABLE_INVALID')
    return DrawWireMap(m['position_address'], m['position_count'], m['word_order'], float(m['metres_per_count']), m['basis'])


class DrawWireReader:
    """Read-only (function 0x03, query mode) draw-wire samples in the lift_sensor contract."""

    def __init__(self, bus, config):
        self.bus = bus; self.station = device(bus.config, 'OID_DRAW_WIRE')['station']; self.map = draw_wire_map(config)

    def sample(self):
        from .lift_sensor import LiftSample, CHECKED
        regs, raw = self.bus.read_holding(self.station, self.map.position_address, self.map.position_count)
        if self.map.position_count == 2:
            hi, lo = (regs[0], regs[1]) if self.map.word_order == 'HIGH_FIRST' else (regs[1], regs[0])
            counts = (hi << 16) | lo
        else:
            counts = regs[0]
        return LiftSample(reading_m=counts * self.map.metres_per_count, received_monotonic_ns=time.monotonic_ns(),
                          integrity=CHECKED, raw_hex=raw.hex())


class KincoLift:
    """Kinco iSMK on the bus: status reads with the manual's known addresses; move frames only with every needed
    object address configured with its basis and commands explicitly enabled (refused by the configuration check)."""

    def __init__(self, bus, config, commands_enabled=False):
        self.bus = bus; self.station = device(bus.config, 'KINCO_ISMK_LIFT')['station']
        objects = dict((config or {}).get('objects') or {})
        self.objects = {k: dict(address=v, basis=KINCO_KNOWN_BASIS) for k, v in KINCO_KNOWN.items()}
        for name, row in objects.items():
            if not isinstance(row, dict) or type(row.get('address')) is not int or not str(row.get('basis', '')).strip():
                raise ValueError('KINCO_OBJECT_INVALID:' + name)
            self.objects[name] = dict(address=row['address'], basis=row['basis'])
        self.commands_enabled = bool(commands_enabled)

    def status(self):
        word, _ = self.bus.read_holding(self.station, self.objects['6041.00']['address'], 1)
        errors, _ = self.bus.read_holding(self.station, self.objects['2601.00']['address'], 1)
        return dict(statusword=word[0], error_2601=errors[0])

    def move_frames(self, target_counts):
        """The frames of one absolute move (6060=1, enable 0x06->0x0F, 607A target, trigger 0x2F->0x3F). Refused unless
        commands are enabled and every move object has a configured address with basis (never guessed)."""
        if not self.commands_enabled:
            raise ValueError('LIFT_INTERFACE_NOT_AVAILABLE: lift commands are not enabled')
        missing = [k for k in KINCO_MOVE_OBJECTS if k not in self.objects]
        if missing:
            raise ValueError('KINCO_OBJECT_ADDRESS_REQUIRED:' + ','.join(missing))
        if type(target_counts) is not int or not -2 ** 31 <= target_counts < 2 ** 31:
            raise ValueError('KINCO_TARGET_INVALID')
        cw = self.objects['6040.00']['address']; u = target_counts & 0xFFFFFFFF
        frames = [write_single_request(self.station, self.objects['6060.00']['address'], 1)]
        frames += [write_single_request(self.station, cw, v) for v in CONTROL_ENABLE]
        # 32-bit objects: two registers, low word first (task 6.1).
        frames.append(write_multiple_request(self.station, self.objects['607A.00']['address'], [u & 0xFFFF, u >> 16]))
        frames += [write_single_request(self.station, cw, v) for v in CONTROL_ABSOLUTE]
        return frames
