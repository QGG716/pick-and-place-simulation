"""Task 2026-12-07 section 6: the one RS-485 bus owner, frames and fail-closed device adapters (fake port only)."""
import struct

import pytest

from unloading_sim.workbench.single_carton import rs485_bus as rb


def config(**over):
    c = dict(port='/dev/ttyUSB9', port_basis='test', baudrate=19200, baudrate_basis='test', response_timeout_s=0.2,
             response_timeout_s_basis='test',
             devices=[dict(name='lift', kind='KINCO_ISMK_LIFT', station=2, basis='t'),
                      dict(name='wire', kind='OID_DRAW_WIRE', station=3, basis='t')])
    c.update(over)
    return c


def test_crc_and_frames_match_the_modbus_reference():
    # Modbus reference example: station 1, read 0x03 from 0x0000 count 10 -> CRC 0xCDC5 (bytes C5 CD)
    assert rb.read_holding_request(1, 0, 10).hex() == '0103000000' '0a' 'c5cd'
    f = rb.write_multiple_request(2, 0x4000, [0x1234, 0x0001])
    assert f[:7] == bytes([2, 0x10, 0x40, 0x00, 0x00, 0x02, 0x04]) and struct.unpack('<H', f[-2:])[0] == rb.crc16(f[:-2])


def test_parse_response_checks_crc_station_and_exceptions():
    req = rb.read_holding_request(3, 0x10, 2)
    body = bytes([3, 3, 4, 0, 1, 0, 2]); good = body + struct.pack('<H', rb.crc16(body))
    assert rb.parse_response(req, good) == [1, 2]
    with pytest.raises(ValueError, match='CRC'):
        rb.parse_response(req, good[:-1] + b'\x00')
    exc = bytes([3, 0x83, 2]); exc += struct.pack('<H', rb.crc16(exc))
    with pytest.raises(ValueError, match='RS485_EXCEPTION:2'):
        rb.parse_response(req, exc)


def test_bus_config_refuses_station_conflicts_and_mixed_baud():
    rb.bus_config(config())
    with pytest.raises(ValueError, match='STATION_CONFLICT'):
        rb.bus_config(config(devices=[dict(name='lift', kind='KINCO_ISMK_LIFT', station=1, basis='t'),
                                      dict(name='wire', kind='OID_DRAW_WIRE', station=1, basis='t')]))
    with pytest.raises(ValueError, match='BAUDRATE'):
        rb.bus_config(config(baudrate=57600))
    c = config(); c['baudrate_basis'] = ''
    with pytest.raises(ValueError, match='BASIS_REQUIRED:baudrate'):
        rb.bus_config(c)


class FakePort:
    """Answers each request from a table; records the order of requests on the wire."""

    def __init__(self, answers):
        self.answers = answers; self.wire = []; self.pending = b''; self.closed = False

    def reset_input_buffer(self):
        self.pending = b''

    def write(self, data):
        self.wire.append(bytes(data)); self.pending = self.answers(bytes(data))

    def flush(self):
        pass

    def read(self, n):
        out, self.pending = self.pending[:n], self.pending[n:]
        return out

    def close(self):
        self.closed = True


def answer(req):
    if req[1] == 0x03:
        count = struct.unpack('>H', req[4:6])[0]
        body = bytes([req[0], 3, 2 * count]) + b''.join(struct.pack('>H', 100 + i) for i in range(count))
        return body + struct.pack('<H', rb.crc16(body))
    return req


def test_bus_owner_serialises_transactions_on_one_port():
    port = FakePort(answer)
    bus = rb.BusOwner(config(), open_port=lambda path, baud: port).start()
    try:
        regs, raw = bus.read_holding(3, 0x20, 2)
        assert regs == [100, 101]
        bus.write_single(2, 0x3100, 0x06)
        assert [w[0] for w in port.wire] == [3, 2]
    finally:
        bus.close()
    assert port.closed


def test_draw_wire_needs_the_manufacturer_register_table():
    bus = rb.BusOwner(config(), open_port=lambda p, b: FakePort(answer))
    with pytest.raises(ValueError, match='DRAW_WIRE_REGISTER_TABLE_REQUIRED'):
        rb.DrawWireReader(bus, {})
    bus.start()
    try:
        r = rb.DrawWireReader(bus, dict(register_map=dict(position_address=0, position_count=2, word_order='HIGH_FIRST',
                                                          metres_per_count=1e-4, basis='test table')))
        s = r.sample()
        assert s.reading_m == pytest.approx(((100 << 16) | 101) * 1e-4) and s.integrity == 'CHECKED'
    finally:
        bus.close()


def test_kinco_move_frames_are_refused_without_enabled_commands_and_configured_objects():
    bus = rb.BusOwner(config(), open_port=lambda p, b: FakePort(answer))
    lift = rb.KincoLift(bus, {})
    with pytest.raises(ValueError, match='LIFT_INTERFACE_NOT_AVAILABLE'):
        lift.move_frames(1000)
    lift = rb.KincoLift(bus, {}, commands_enabled=True)
    with pytest.raises(ValueError, match='KINCO_OBJECT_ADDRESS_REQUIRED:6060.00,607A.00'):
        lift.move_frames(1000)
    objs = {k: dict(address=0x5000 + i, basis='test') for i, k in enumerate(rb.KINCO_MOVE_OBJECTS)}
    frames = rb.KincoLift(bus, dict(objects=objs), commands_enabled=True).move_frames(-2)
    cw = [struct.unpack('>H', f[4:6])[0] for f in frames if f[1] == 0x06 and struct.unpack('>H', f[2:4])[0] == 0x3100]
    assert cw == [0x06, 0x0F, 0x2F, 0x3F]
    target = [f for f in frames if f[1] == 0x10][0]
    assert struct.unpack('>HH', target[7:11]) == (0xFFFE, 0xFFFF)     # -2, low word first
