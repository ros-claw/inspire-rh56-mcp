"""Modbus RTU / RS485 backend for Inspire RH56 dexterous hand.

Real hardware communicates over a USB-RS485 adapter (e.g. /dev/ttyUSB0) using
standard Modbus RTU at 115200 8N1. The default slave id read from the HAND_ID
register is usually 2.

This module is kept self-contained so the MCP server can use it alongside the
existing CAN backend without importing the full rosclaw-rh56 runtime.
"""
from __future__ import annotations

import errno
import struct
import sys
import termios
import threading
import time
from dataclasses import dataclass
from typing import Any, Dict, List, Optional

# Optional dependency; tests can mock it.
try:
    import serial

    _HAS_SERIAL = True
except ImportError:  # pragma: no cover
    serial = None  # type: ignore
    _HAS_SERIAL = False


# ---------------------------------------------------------------------------
# Protocol constants
# ---------------------------------------------------------------------------


class Register:
    """Holding register addresses for the RH56 Modbus RTU protocol."""

    HAND_ID = 0x03E8
    BAUD_RATE = 0x03EA
    CLEAR_ERROR = 0x03EC
    SAVE = 0x03ED
    RESET_PARA = 0x03EE

    CURRENT_LIMIT = 0x03FC
    DEFAULT_SPEED_SET = 0x0408
    DEFAULT_FORCE_SET = 0x0414

    VLTAGE = 0x05C0
    POS_SET = 0x05C2
    ANGLE_SET = 0x05CE
    FORCE_SET = 0x05DA
    SPEED_SET = 0x05F2

    POS_ACT = 0x05FE
    ANGLE_ACT = 0x060A
    FORCE_ACT = 0x062E
    CURRENT = 0x063A
    ERROR = 0x0646
    STATUS = 0x064C
    TEMP = 0x0652


DOF_NAMES = ["little", "ring", "middle", "index", "thumb", "thumb_rot"]

POS_MIN = 0
POS_MAX = 2000
ANGLE_MIN = 0
ANGLE_MAX = 2000
SPEED_MAX = 1000
FORCE_MAX = 1000

BAUDRATE_DEFAULT = 115200


# ---------------------------------------------------------------------------
# Low-level Modbus helpers
# ---------------------------------------------------------------------------


def _crc16_modbus(data: bytes) -> int:
    crc = 0xFFFF
    for b in data:
        crc ^= b
        for _ in range(8):
            if crc & 1:
                crc = (crc >> 1) ^ 0xA001
            else:
                crc >>= 1
    return crc


def build_read_holding_registers(slave_id: int, start_addr: int, quantity: int) -> bytes:
    if not (1 <= slave_id <= 247):
        raise ValueError(f"Invalid Modbus slave id: {slave_id}")
    if not (1 <= quantity <= 125):
        raise ValueError(f"Invalid quantity: {quantity}")
    body = bytes([slave_id, 0x03]) + struct.pack(">HH", start_addr, quantity)
    crc = _crc16_modbus(body)
    return body + struct.pack("<H", crc)


def build_write_multiple_registers(slave_id: int, start_addr: int, values: List[int]) -> bytes:
    if not (1 <= len(values) <= 123):
        raise ValueError(f"Invalid register count: {len(values)}")
    byte_count = len(values) * 2
    data = b"".join(struct.pack(">H", v & 0xFFFF) for v in values)
    body = (
        bytes([slave_id, 0x10])
        + struct.pack(">HH", start_addr, len(values))
        + bytes([byte_count])
        + data
    )
    crc = _crc16_modbus(body)
    return body + struct.pack("<H", crc)


def build_write_single_register(slave_id: int, addr: int, value: int) -> bytes:
    body = bytes([slave_id, 0x06]) + struct.pack(">HH", addr, value & 0xFFFF)
    crc = _crc16_modbus(body)
    return body + struct.pack("<H", crc)


def verify_modbus_response(response: bytes, slave_id: int, function_code: int) -> bool:
    if len(response) < 5:
        return False
    if response[0] != slave_id:
        return False
    if response[1] != function_code:
        return False
    crc_received = struct.unpack("<H", response[-2:])[0]
    crc_computed = _crc16_modbus(response[:-2])
    return crc_received == crc_computed


def parse_read_response(response: bytes) -> List[int]:
    if len(response) < 5 or response[1] != 0x03:
        return []
    byte_count = response[2]
    if len(response) != 5 + byte_count:
        return []
    return [
        struct.unpack(">H", response[3 + i : 3 + i + 2])[0]
        for i in range(0, byte_count, 2)
    ]


def to_signed_16(value: int) -> int:
    return value if value < 32768 else value - 65536


# ---------------------------------------------------------------------------
# Protocol encoder/decoder
# ---------------------------------------------------------------------------


class InspireModbusProtocol:
    """High-level encoder/decoder for Inspire RH56 Modbus RTU."""

    def __init__(self, device_id: int = 2):
        self.device_id = device_id

    def read_angle_actual(self) -> bytes:
        return build_read_holding_registers(self.device_id, Register.ANGLE_ACT, 6)

    def read_force_actual(self) -> bytes:
        return build_read_holding_registers(self.device_id, Register.FORCE_ACT, 6)

    def read_current(self) -> bytes:
        return build_read_holding_registers(self.device_id, Register.CURRENT, 6)

    def read_error(self) -> bytes:
        return build_read_holding_registers(self.device_id, Register.ERROR, 6)

    def read_status(self) -> bytes:
        return build_read_holding_registers(self.device_id, Register.STATUS, 6)

    def read_temperature(self) -> bytes:
        return build_read_holding_registers(self.device_id, Register.TEMP, 6)

    def read_voltage(self) -> bytes:
        return build_read_holding_registers(self.device_id, Register.VLTAGE, 1)

    def write_angle_set(self, angles: List[int]) -> bytes:
        if len(angles) != 6:
            raise ValueError("angles must have 6 values")
        return build_write_multiple_registers(self.device_id, Register.ANGLE_SET, angles)

    def write_speed_set(self, speeds: List[int]) -> bytes:
        if len(speeds) != 6:
            raise ValueError("speeds must have 6 values")
        return build_write_multiple_registers(self.device_id, Register.SPEED_SET, speeds)

    def write_force_set(self, forces: List[int]) -> bytes:
        if len(forces) != 6:
            raise ValueError("forces must have 6 values")
        return build_write_multiple_registers(self.device_id, Register.FORCE_SET, forces)

    def write_clear_error(self) -> bytes:
        return build_write_single_register(self.device_id, Register.CLEAR_ERROR, 1)

    def decode_angle_actual(self, response: bytes) -> Optional[List[int]]:
        vals = parse_read_response(response)
        return vals if len(vals) == 6 else None

    def decode_force_actual(self, response: bytes) -> Optional[List[int]]:
        vals = parse_read_response(response)
        if len(vals) != 6:
            return None
        return [to_signed_16(v) for v in vals]

    def decode_current(self, response: bytes) -> Optional[List[int]]:
        vals = parse_read_response(response)
        if len(vals) != 6:
            return None
        return [to_signed_16(v) for v in vals]

    def decode_temperature(self, response: bytes) -> Optional[List[int]]:
        vals = parse_read_response(response)
        return vals if len(vals) == 6 else None

    def decode_error(self, response: bytes) -> Optional[List[int]]:
        vals = parse_read_response(response)
        return vals if len(vals) == 6 else None

    def decode_status(self, response: bytes) -> Optional[List[int]]:
        vals = parse_read_response(response)
        return vals if len(vals) == 6 else None


# ---------------------------------------------------------------------------
# Serial transport
# ---------------------------------------------------------------------------


def _clear_hupcl(ser: Any) -> None:
    """Keep DTR asserted when the port is closed.

    The default termios ``HUPCL`` flag drops DTR on the last close.  Some
    USB-RS485 adapters interpret that drop as a reset and then fail to reopen.
    Clearing ``HUPCL`` keeps DTR high across close/reopen cycles.
    """
    if not hasattr(ser, "fd") or ser.fd is None:
        return
    try:
        attrs = termios.tcgetattr(ser.fd)
        attrs[2] &= ~termios.HUPCL
        termios.tcsetattr(ser.fd, termios.TCSANOW, attrs)
    except Exception:
        pass


class SerialModbusTransport:
    """Serial RS485 backend for Modbus RTU with FTDI/CH340 hardening.

    Hardening measures:

    * ``threading.RLock`` semantics are provided by the caller (``RH56ModbusBridge``).
    * ``exclusive=True`` on Linux blocks concurrent opens.
    * Explicit 115200/8N1, no flow control, write timeout.
    * ``HUPCL`` cleared so DTR stays asserted across closes.
    * Two-stage Modbus read: read the 3-byte header first, then exactly the
      remaining payload + CRC.  This avoids the full-timeout blocking that
      occurs when ``read(64)`` is asked for a 17-byte response.
    * ``flush_input()`` drains stale write-ACKs before each transaction.
    * OSError(errno.EIO) is caught and re-raised with an actionable message so
      the operator knows the FTDI adapter needs a reset/replug.
    """

    def __init__(
        self,
        port: str = "/dev/ttyUSB0",
        baudrate: int = BAUDRATE_DEFAULT,
        timeout_s: float = 0.2,
        device_id: int = 2,
    ):
        self.port = port
        self.baudrate = baudrate
        self.timeout_s = timeout_s
        self.device_id = device_id
        self._ser: Any = None
        self._read_buffer = b""
        self.last_error: Optional[str] = None

    def open(self) -> None:
        if not _HAS_SERIAL:
            raise RuntimeError(
                "pyserial is not installed. Install it with: pip install pyserial"
            )
        if self._ser is not None and self._ser.is_open:
            return
        kwargs: dict = {
            "port": self.port,
            "baudrate": self.baudrate,
            "bytesize": 8,
            "parity": "N",
            "stopbits": 1,
            "timeout": self.timeout_s,
            "write_timeout": self.timeout_s,
            "exclusive": sys.platform.startswith("linux"),
            "rtscts": False,
            "dsrdtr": False,
            "xonxoff": False,
        }
        self._ser = serial.Serial(**kwargs)
        _clear_hupcl(self._ser)
        # Give the USB-serial firmware a moment to settle after open; rapid
        # open -> read/write cycles can trigger control-message timeouts.
        time.sleep(0.05)
        self.last_error = None

    def close(self) -> None:
        if self._ser and self._ser.is_open:
            try:
                self._ser.reset_input_buffer()
                self._ser.reset_output_buffer()
            except Exception:
                pass
            try:
                self._ser.flush()
            except Exception:
                pass
            time.sleep(0.05)
            try:
                self._ser.close()
            except Exception:
                pass
        self._ser = None

    def is_open(self) -> bool:
        return self._ser is not None and self._ser.is_open

    def flush_input(self) -> None:
        """Discard any stale bytes (e.g. unread write-ACKs) from the RX buffer."""
        if not self._ser:
            raise RuntimeError("Serial port not open")
        try:
            self._ser.reset_input_buffer()
        except OSError as exc:
            self._raise_serial_error(exc, "flush_input")

    def write(self, data: bytes) -> None:
        if not self._ser:
            raise RuntimeError("Serial port not open")
        try:
            self._ser.write(data)
            self._ser.flush()
        except OSError as exc:
            self._raise_serial_error(exc, "write")

    def read(self, n: int, timeout_s: Optional[float] = None) -> bytes:
        if not self._ser:
            raise RuntimeError("Serial port not open")
        old_timeout = self._ser.timeout
        try:
            if timeout_s is not None:
                self._ser.timeout = timeout_s
            try:
                return self._ser.read(n)
            except OSError as exc:
                self._raise_serial_error(exc, "read")
        finally:
            self._ser.timeout = old_timeout

    def _read_exact(self, n: int, timeout_s: float) -> bytes:
        """Read exactly ``n`` bytes, consuming any over-read from a prior call."""
        data = b""
        # First consume from the leftover buffer (populated when the serial
        # driver returns more bytes than requested, which MagicMock also does).
        if len(self._read_buffer) >= n:
            data = self._read_buffer[:n]
            self._read_buffer = self._read_buffer[n:]
            return data
        data = self._read_buffer
        self._read_buffer = b""
        needed = n - len(data)
        deadline = time.time() + timeout_s
        while needed > 0 and time.time() < deadline:
            chunk = self.read(needed, timeout_s=timeout_s)
            if not chunk:
                break
            data += chunk
            if len(data) >= n:
                self._read_buffer = data[n:]
                return data[:n]
            needed = n - len(data)
        return data

    def _raise_serial_error(self, exc: OSError, operation: str) -> None:
        """Classify OSError and re-raise with a helpful message."""
        if exc.errno == errno.EIO:
            raise RuntimeError(
                f"Serial EIO during {operation} on {self.port}: "
                "FTDI/USB-serial adapter is stuck. Unplug/replug or power-cycle it."
            ) from exc
        raise RuntimeError(f"Serial error during {operation} on {self.port}: {exc}") from exc

    def transact(self, request: bytes, expected_min_len: int, timeout_s: float = 0.3) -> bytes:
        if not self._ser:
            raise RuntimeError("Serial port not open")

        slave_id = request[0] if request else 0
        function_code = request[1] if len(request) > 1 else 0
        last_error: Optional[str] = None

        for attempt in range(3):
            # Discard any stale bytes before each attempt.
            try:
                self.flush_input()
                self._read_buffer = b""
            except Exception as exc:
                last_error = f"flush_input failed: {exc}"
                time.sleep(0.02)
                continue

            try:
                self.write(request)
            except RuntimeError:
                raise
            except Exception as exc:
                last_error = f"write failed: {exc}"
                time.sleep(0.02)
                continue

            # Two-stage read: header first, then the exact remaining payload.
            try:
                head = self._read_exact(3, timeout_s=timeout_s)
            except RuntimeError:
                raise
            except Exception as exc:
                last_error = f"read header failed: {exc}"
                time.sleep(0.02)
                continue

            if len(head) < 3:
                last_error = f"short header ({len(head)} bytes)"
                time.sleep(0.02)
                continue

            if head[0] != slave_id:
                last_error = f"wrong slave id in response: {head[0]}"
                time.sleep(0.02)
                continue

            # Exception frame (func | 0x80) is 5 bytes total;
            # normal frame carries head[2] payload bytes + 2-byte CRC.
            remaining = 2 if (head[1] & 0x80) else head[2] + 2
            try:
                payload = self._read_exact(remaining, timeout_s=timeout_s)
            except RuntimeError:
                raise
            except Exception as exc:
                last_error = f"read payload failed: {exc}"
                time.sleep(0.02)
                continue

            if len(payload) < remaining:
                last_error = f"short payload ({len(payload)} < {remaining} bytes)"
                time.sleep(0.02)
                continue

            response = head + payload
            if verify_modbus_response(response, slave_id, function_code):
                self.last_error = None
                return response

            last_error = "CRC/slave/function mismatch"
            time.sleep(0.02)

        self.last_error = last_error
        if last_error:
            raise RuntimeError(f"Modbus transaction failed after 3 attempts: {last_error}")
        return b""


# ---------------------------------------------------------------------------
# Bridge
# ---------------------------------------------------------------------------


@dataclass
class RH56ModbusState:
    """Aggregated state from one full read cycle."""

    angle_actual: Dict[str, Optional[int]] = None  # type: ignore
    force_actual: Dict[str, Optional[int]] = None  # type: ignore
    current: Dict[str, Optional[int]] = None  # type: ignore
    status: Dict[str, Optional[int]] = None  # type: ignore
    error: Dict[str, Optional[int]] = None  # type: ignore
    temperature: Dict[str, Optional[int]] = None  # type: ignore
    voltage: Optional[int] = None

    def __post_init__(self):
        for field_name in ["angle_actual", "force_actual", "current", "status", "error", "temperature"]:
            if getattr(self, field_name) is None:
                setattr(self, field_name, {name: None for name in DOF_NAMES})


class RH56ModbusBridge:
    """High-level bridge for RH56 over Modbus RTU / RS485."""

    def __init__(self):
        self.transport = SerialModbusTransport()
        self.protocol = InspireModbusProtocol()
        # Re-entrant lock: gesture commands may call connect() while already
        # holding the lock, and FTDI adapters crash on concurrent serial reads.
        self._lock = threading.RLock()

    @property
    def health(self) -> Dict[str, Any]:
        return {
            "connected": self.is_connected(),
            "port": getattr(self.transport, "port", None),
            "last_error": getattr(self.transport, "last_error", None),
        }

    def connect(
        self,
        port: str = "/dev/ttyUSB0",
        device_id: int = 2,
        baudrate: int = BAUDRATE_DEFAULT,
        timeout_s: float = 0.2,
    ) -> None:
        with self._lock:
            self.protocol = InspireModbusProtocol(device_id=device_id)
            self.transport = SerialModbusTransport(
                port=port,
                device_id=device_id,
                baudrate=baudrate,
                timeout_s=timeout_s,
            )
            self.transport.open()

    def disconnect(self) -> None:
        with self._lock:
            self.transport.close()

    def is_connected(self) -> bool:
        return self.transport.is_open()

    def require_connected(self) -> None:
        if not self.is_connected():
            raise RuntimeError("Not connected. Call connect_hand_modbus() first.")

    def _read_named(
        self,
        request: bytes,
        decoder,
        expected_len: int,
        timeout_s: float = 0.3,
    ) -> Optional[Dict[str, Any]]:
        response = self.transport.transact(request, expected_len, timeout_s=timeout_s)
        if not verify_modbus_response(response, self.protocol.device_id, request[1]):
            return None
        values = decoder(response)
        if values is None:
            return None
        return {name: values[i] for i, name in enumerate(DOF_NAMES)}

    def get_force_actual(self) -> Optional[Dict[str, int]]:
        """Return signed FORCE_ACT per DOF (grams-force)."""
        self.require_connected()
        return self._read_named(
            self.protocol.read_force_actual(),
            self.protocol.decode_force_actual,
            expected_len=17,
        )

    def get_status(self) -> Optional[Dict[str, int]]:
        self.require_connected()
        return self._read_named(
            self.protocol.read_status(),
            self.protocol.decode_status,
            expected_len=17,
        )

    def get_error(self) -> Optional[Dict[str, int]]:
        self.require_connected()
        return self._read_named(
            self.protocol.read_error(),
            self.protocol.decode_error,
            expected_len=17,
        )

    def get_temperature(self) -> Optional[Dict[str, int]]:
        self.require_connected()
        return self._read_named(
            self.protocol.read_temperature(),
            self.protocol.decode_temperature,
            expected_len=17,
        )

    def get_current(self) -> Optional[Dict[str, int]]:
        self.require_connected()
        return self._read_named(
            self.protocol.read_current(),
            self.protocol.decode_current,
            expected_len=17,
        )

    def get_angle_actual(self) -> Optional[Dict[str, int]]:
        self.require_connected()
        return self._read_named(
            self.protocol.read_angle_actual(),
            self.protocol.decode_angle_actual,
            expected_len=17,
        )

    def get_full_state(self) -> Dict[str, Any]:
        """Return the most recent full state as a JSON-safe dict."""
        self.require_connected()
        state = RH56ModbusState()
        state.angle_actual = self.get_angle_actual() or {name: None for name in DOF_NAMES}
        state.force_actual = self.get_force_actual() or {name: None for name in DOF_NAMES}
        state.current = self.get_current() or {name: None for name in DOF_NAMES}
        state.status = self.get_status() or {name: None for name in DOF_NAMES}
        state.error = self.get_error() or {name: None for name in DOF_NAMES}
        state.temperature = self.get_temperature() or {name: None for name in DOF_NAMES}

        voltage_resp = self.transport.transact(self.protocol.read_voltage(), 7, timeout_s=0.3)
        if verify_modbus_response(voltage_resp, self.protocol.device_id, 0x03):
            vals = parse_read_response(voltage_resp)
            if vals:
                state.voltage = vals[0]

        return {
            "angle_actual": state.angle_actual,
            "force_actual": state.force_actual,
            "current": state.current,
            "status": state.status,
            "error": state.error,
            "temperature": state.temperature,
            "voltage": state.voltage,
            "status_bits": {
                name: _decode_status_bits(v) if v is not None else []
                for name, v in (state.status or {}).items()
            },
            "error_bits": {
                name: _decode_fault(v) if v is not None else "No fault"
                for name, v in (state.error or {}).items()
            },
        }

    def set_angles(self, angles: Dict[str, int]) -> None:
        self.require_connected()
        values = [int(angles.get(name, 0)) for name in DOF_NAMES]
        request = self.protocol.write_angle_set(values)
        self.transport.write(request)

    def set_speeds(self, speeds: Dict[str, int]) -> None:
        self.require_connected()
        values = [int(speeds.get(name, 200)) for name in DOF_NAMES]
        request = self.protocol.write_speed_set(values)
        self.transport.write(request)

    def set_forces(self, forces: Dict[str, int]) -> None:
        self.require_connected()
        values = [int(forces.get(name, 300)) for name in DOF_NAMES]
        request = self.protocol.write_force_set(values)
        self.transport.write(request)

    def clear_error(self) -> None:
        self.require_connected()
        request = self.protocol.write_clear_error()
        self.transport.write(request)


# ---------------------------------------------------------------------------
# Diagnostic decoders
# ---------------------------------------------------------------------------


def _decode_fault(fault_code: int) -> str:
    if fault_code == 0:
        return "No fault"
    faults = {
        0x01: "Overcurrent",
        0x02: "Overtemperature",
        0x04: "Position limit exceeded",
        0x08: "Communication timeout",
        0x10: "Motor fault",
        0x20: "Sensor fault",
    }
    active = [desc for code, desc in faults.items() if fault_code & code]
    return ", ".join(active) if active else f"Unknown fault ({fault_code})"


def _decode_status_bits(status: int) -> List[str]:
    bits = []
    if status & 0x01:
        bits.append("running")
    if status & 0x02:
        bits.append("in_position")
    if status & 0x04:
        bits.append("current_protection")
    if status & 0x08:
        bits.append("force_protection")
    if status & 0x10:
        bits.append("temp_protection")
    return bits


# Backwards-compatible aliases for imports
decode_fault = _decode_fault
decode_status_bits = _decode_status_bits
