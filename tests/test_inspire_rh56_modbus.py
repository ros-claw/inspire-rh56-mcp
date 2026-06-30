"""Unit tests for the Modbus RTU backend."""
from __future__ import annotations

from unittest.mock import MagicMock, patch

from inspire_rh56_modbus import (
    DOF_NAMES,
    InspireModbusProtocol,
    SerialModbusTransport,
    RH56ModbusBridge,
    build_read_holding_registers,
    build_write_multiple_registers,
    parse_read_response,
    to_signed_16,
    verify_modbus_response,
)


def _crc16_modbus(data: bytes) -> int:
    """Reference CRC implementation."""
    crc = 0xFFFF
    for b in data:
        crc ^= b
        for _ in range(8):
            if crc & 1:
                crc = (crc >> 1) ^ 0xA001
            else:
                crc >>= 1
    return crc


def test_read_frame_structure():
    frame = build_read_holding_registers(2, 0x062E, 6)
    assert frame[0] == 2
    assert frame[1] == 0x03
    # CRC is last 2 bytes, little-endian
    assert len(frame) == 8
    assert _crc16_modbus(frame[:-2]) == int.from_bytes(frame[-2:], "little")


def test_write_frame_structure():
    frame = build_write_multiple_registers(2, 0x05CE, [1000] * 6)
    assert frame[0] == 2
    assert frame[1] == 0x10
    assert _crc16_modbus(frame[:-2]) == int.from_bytes(frame[-2:], "little")


def test_parse_read_response():
    # Build a fake response: slave=2, func=3, byte_count=12, 6 register values, CRC
    values = [100, 200, 300, 400, 500, 600]
    body = bytes([2, 0x03, 12]) + b"".join(v.to_bytes(2, "big") for v in values)
    crc = _crc16_modbus(body)
    response = body + crc.to_bytes(2, "little")
    assert parse_read_response(response) == values


def test_verify_modbus_response():
    values = [10, 20, 30, 40, 50, 60]
    body = bytes([2, 0x03, 12]) + b"".join(v.to_bytes(2, "big") for v in values)
    crc = _crc16_modbus(body)
    response = body + crc.to_bytes(2, "little")
    assert verify_modbus_response(response, 2, 0x03)
    assert not verify_modbus_response(response, 3, 0x03)


def test_to_signed_16():
    assert to_signed_16(0) == 0
    assert to_signed_16(32767) == 32767
    assert to_signed_16(65535) == -1
    assert to_signed_16(65000) == -536


def test_protocol_force_decoder_signed():
    proto = InspireModbusProtocol(device_id=2)
    values = [0, 100, 65535, 32768, 32767, 40000]
    body = bytes([2, 0x03, 12]) + b"".join(v.to_bytes(2, "big") for v in values)
    crc = _crc16_modbus(body)
    response = body + crc.to_bytes(2, "little")
    decoded = proto.decode_force_actual(response)
    assert decoded == [0, 100, -1, -32768, 32767, -25536]


def test_transport_open_missing_serial():
    transport = SerialModbusTransport()
    with patch("inspire_rh56_modbus._HAS_SERIAL", False):
        try:
            transport.open()
        except RuntimeError as e:
            assert "pyserial is not installed" in str(e)


def test_bridge_full_state_with_mock_serial():
    proto = InspireModbusProtocol(device_id=2)
    bridge = RH56ModbusBridge()

    def _make_response(registers: list[int]) -> bytes:
        body = bytes([2, 0x03, len(registers) * 2]) + b"".join(
            v.to_bytes(2, "big") for v in registers
        )
        crc = _crc16_modbus(body)
        return body + crc.to_bytes(2, "little")

    # 17-byte responses for 6-register reads; 7-byte for 1-register voltage read
    def _response_for(request: bytes) -> bytes:
        if request == proto.read_angle_actual():
            return _make_response([1000] * 6)
        if request == proto.read_force_actual():
            return _make_response([150] * 6)
        if request == proto.read_current():
            return _make_response([0] * 6)
        if request == proto.read_status():
            return _make_response([0x02] * 6)
        if request == proto.read_error():
            return _make_response([0] * 6)
        if request == proto.read_temperature():
            return _make_response([35] * 6)
        if request == proto.read_voltage():
            return _make_response([240])
        return b""

    mock_serial = MagicMock()
    mock_serial.is_open = True

    def _read(n: int, timeout_s=None):
        req = mock_serial.write.call_args[0][0]
        return _response_for(req)

    mock_serial.read.side_effect = _read

    with patch("inspire_rh56_modbus.serial.Serial", return_value=mock_serial):
        bridge.connect(port="/dev/ttyUSB0", device_id=2)
        state = bridge.get_full_state()

    assert state["force_actual"]["thumb"] == 150
    assert state["temperature"]["thumb"] == 35
    assert state["status_bits"]["thumb"] == ["in_position"]
    assert state["error_bits"]["thumb"] == "No fault"
    assert state["voltage"] == 240


def test_bridge_set_angles():
    bridge = RH56ModbusBridge()
    mock_serial = MagicMock()
    mock_serial.is_open = True

    with patch("inspire_rh56_modbus.serial.Serial", return_value=mock_serial):
        bridge.connect(port="/dev/ttyUSB0", device_id=2)
        bridge.set_angles({name: i * 100 for i, name in enumerate(DOF_NAMES)})

    written = mock_serial.write.call_args[0][0]
    assert written[0] == 2
    assert written[1] == 0x10
    # First register after header contains little=0
    assert written[7] == 0 and written[8] == 0
