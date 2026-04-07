"""
Inspire RH56 Dexterous Hand CAN Bridge

Thread-safe wrapper for RH56 series dexterous hand CAN communication.
Implements the CAN 2.0B protocol as specified in:
- 因时机器人仿人五指灵巧手--CAN增补协议V0.0.2cn.pdf

Protocol Details:
- CAN 2.0B Extended Frame (29-bit ID)
- Baudrate: 1 Mbps
- Device ID: 1-127 configurable

CAN ID Format (29-bit):
    Bits 28-21: Command type (0x50 for hand control)
    Bits 20-14: Reserved (0)
    Bits 13-7:  Target device ID
    Bits 6-0:   Source device ID (0 for master)

Hardware: Inspire Robots RH56DFX/RH56BFX
"""

from __future__ import annotations

import threading
import struct
import time
from typing import Optional, Dict, List, Any, Tuple
from dataclasses import dataclass
from enum import IntEnum

# Try to import CAN library
try:
    import can
    from can import Message
    _HAS_CAN = True
except ImportError:
    _HAS_CAN = False
    Message = Any

# Constants
BAUDRATE = 1000000  # 1 Mbps
POS_MIN = 0
POS_MAX = 65535     # 16-bit position
FORCE_MIN = 0
FORCE_MAX = 4095    # 12-bit force
CURRENT_MIN = 0
CURRENT_MAX = 4095  # 12-bit current
TEMP_MAX_SAFE = 60  # °C
TEMP_CRITICAL = 80  # °C

# Finger definitions
FINGER_NAMES = ["Thumb", "Index", "Middle", "Ring", "Little"]
FINGER_IDS = {name: i for i, name in enumerate(FINGER_NAMES)}
JOINT_COUNT = 11  # Thumb: 3, Others: 2 each

# Control modes
CONTROL_MODES = ["Position", "Force", "Current"]

# CAN Command IDs
class CANCommand(IntEnum):
    # Hand control commands
    HAND_INFO = 0x50        # Get hand information
    HAND_CONTROL = 0x51     # Control all fingers
    FINGER_CONTROL = 0x52   # Control single finger
    STATUS_QUERY = 0x53     # Query status
    PARAM_SET = 0x54        # Set parameter
    PARAM_GET = 0x55        # Get parameter
    FAULT_CLEAR = 0x56      # Clear faults
    EMERGENCY_STOP = 0x57   # Emergency stop
    DEVICE_ID_SET = 0x58    # Set device ID
    SAVE_CONFIG = 0x59      # Save configuration

# Parameter IDs
class ParamID(IntEnum):
    CONTROL_MODE = 0x01
    POSITION_PID = 0x02
    FORCE_PID = 0x03
    CURRENT_PID = 0x04
    FINGER_OFFSET = 0x05
    FINGER_LIMIT = 0x06


@dataclass
class FingerStatus:
    """Status of a single finger."""
    position: int
    current: int
    temperature: int
    fault_code: int
    fault_desc: str


@dataclass
class HandInfo:
    """Hand hardware information."""
    model: str
    firmware_major: int
    firmware_minor: int
    firmware_patch: int
    serial_number: str
    joint_count: int


class RH56CANBridge:
    """Thread-safe bridge for RH56 hand CAN communication."""

    def __init__(self):
        self._bus: Optional[can.interface.Bus] = None
        self._lock = threading.Lock()
        self.interface: str = "can0"
        self.device_id: int = 1
        self._connected = False

        # Status cache
        self._last_status: Dict[str, Any] = {}
        self._status_timestamp: float = 0

    def _build_can_id(self, cmd: int, target_id: int = None, source_id: int = 0) -> int:
        """Build 29-bit CAN ID.

        Format:
            Bits 28-21: Command (8 bits)
            Bits 20-14: Reserved (7 bits, 0)
            Bits 13-7:  Target device ID (7 bits)
            Bits 6-0:   Source device ID (7 bits)
        """
        if target_id is None:
            target_id = self.device_id

        can_id = (cmd << 21) | (target_id << 7) | source_id
        return can_id

    def _parse_can_id(self, can_id: int) -> Tuple[int, int, int]:
        """Parse 29-bit CAN ID into command, target, source."""
        cmd = (can_id >> 21) & 0xFF
        target = (can_id >> 7) & 0x7F
        source = can_id & 0x7F
        return cmd, target, source

    def connect(self, interface: str = "can0", device_id: int = 1) -> None:
        """Connect to hand via CAN bus."""
        if not _HAS_CAN:
            raise RuntimeError(
                "python-can library not installed. "
                "Install with: pip install python-can"
            )

        with self._lock:
            if self._connected:
                return

            self.interface = interface
            self.device_id = device_id

            try:
                self._bus = can.interface.Bus(
                    channel=interface,
                    bustype='socketcan',
                    bitrate=BAUDRATE
                )
                self._connected = True
            except Exception as e:
                raise ConnectionError(f"Failed to open CAN interface {interface}: {e}")

            # Verify connection by querying hand info
            try:
                info = self._query_hand_info()
                if info is None:
                    self._bus.shutdown()
                    self._bus = None
                    self._connected = False
                    raise ConnectionError("No response from hand. Check device ID and wiring.")
            except Exception as e:
                self._bus.shutdown()
                self._bus = None
                self._connected = False
                raise ConnectionError(f"Hand not responding: {e}")

    def disconnect(self) -> None:
        """Disconnect from hand."""
        with self._lock:
            if self._bus:
                self._bus.shutdown()
                self._bus = None
            self._connected = False

    def is_connected(self) -> bool:
        """Check if connected to hand."""
        return self._connected

    def require_connected(self) -> None:
        """Raise if not connected."""
        if not self._connected:
            raise RuntimeError("Not connected to hand. Call connect_hand() first.")

    def _send_message(self, cmd: int, data: bytes, target_id: int = None,
                     timeout: float = 0.5) -> Optional[Message]:
        """Send CAN message and wait for response."""
        if not self._bus:
            return None

        can_id = self._build_can_id(cmd, target_id)
        msg = Message(arbitration_id=can_id, data=data, is_extended_id=True)

        self._bus.send(msg)

        # Wait for response
        start = time.time()
        while time.time() - start < timeout:
            response = self._bus.recv(timeout=0.05)
            if response and (response.arbitration_id >> 21) & 0xFF == cmd + 0x80:
                return response
        return None

    def _send_broadcast(self, cmd: int, data: bytes) -> None:
        """Send broadcast CAN message (no response expected)."""
        if not self._bus:
            return

        can_id = self._build_can_id(cmd)
        msg = Message(arbitration_id=can_id, data=data, is_extended_id=True)
        self._bus.send(msg)

    # --- High-level Commands ---

    def _query_hand_info(self) -> Optional[HandInfo]:
        """Query hand information."""
        data = bytes([self.device_id, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00])
        resp = self._send_message(CANCommand.HAND_INFO, data)

        if resp and len(resp.data) >= 8:
            model_code = resp.data[0]
            fw_major = resp.data[1]
            fw_minor = resp.data[2]
            fw_patch = resp.data[3]
            joint_count = resp.data[4]

            models = {0x01: "RH56DFX", 0x02: "RH56BFX", 0x03: "RH56DFX-2R"}
            model = models.get(model_code, f"Unknown({model_code})")

            return HandInfo(
                model=model,
                firmware_major=fw_major,
                firmware_minor=fw_minor,
                firmware_patch=fw_patch,
                serial_number=f"{resp.data[5]:02X}{resp.data[6]:02X}{resp.data[7]:02X}",
                joint_count=joint_count
            )
        return None

    def get_hand_info(self) -> Dict[str, Any]:
        """Get hand hardware information."""
        self.require_connected()

        with self._lock:
            info = self._query_hand_info()
            if info:
                return {
                    "model": info.model,
                    "firmware_version": f"{info.firmware_major}.{info.firmware_minor}.{info.firmware_patch}",
                    "serial_number": info.serial_number,
                    "joint_count": info.joint_count,
                    "can_device_id": self.device_id,
                    "can_interface": self.interface,
                    "can_baudrate": BAUDRATE,
                }
            return {"error": "Failed to query hand info"}

    def get_finger_status(self, finger: Optional[str] = None) -> Dict[str, Any]:
        """Get status of all fingers or specific finger."""
        self.require_connected()

        with self._lock:
            data = bytes([self.device_id, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00])
            resp = self._send_message(CANCommand.STATUS_QUERY, data)

            if not resp or len(resp.data) < 8:
                return {"error": "No response from hand"}

            # Parse status response
            # Data format varies by firmware version
            # Standard format: [device_id, status_byte, pos_high, pos_low, current_high, current_low, temp, fault]

            result = {}

            if finger:
                finger_id = FINGER_IDS.get(finger, 0)
                base_idx = 1 + finger_id * 2

                if len(resp.data) > base_idx + 1:
                    pos = (resp.data[base_idx] << 8) | resp.data[base_idx + 1]
                    result[finger] = {
                        "position": pos,
                        "position_percent": round(pos / POS_MAX * 100, 1),
                    }
            else:
                # Return all fingers
                for i, name in enumerate(FINGER_NAMES):
                    base_idx = 1 + i * 2
                    if len(resp.data) > base_idx + 1:
                        pos = (resp.data[base_idx] << 8) | resp.data[base_idx + 1]
                        result[name] = {
                            "position": pos,
                            "position_percent": round(pos / POS_MAX * 100, 1),
                        }

            return result

    def get_joint_positions(self) -> Dict[str, int]:
        """Get joint positions for all fingers."""
        self.require_connected()

        with self._lock:
            data = bytes([self.device_id, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00])
            resp = self._send_message(CANCommand.STATUS_QUERY, data)

            positions = {}
            if resp and len(resp.data) >= 8:
                for i, name in enumerate(FINGER_NAMES):
                    base_idx = 1 + i * 2
                    if len(resp.data) > base_idx + 1:
                        pos = (resp.data[base_idx] << 8) | resp.data[base_idx + 1]
                        positions[name] = pos

            return positions

    def get_sensor_data(self) -> Dict[str, Any]:
        """Get complete sensor data."""
        self.require_connected()

        with self._lock:
            data = bytes([self.device_id, 0x02, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00])
            resp = self._send_message(CANCommand.STATUS_QUERY, data)

            if not resp or len(resp.data) < 8:
                return {"error": "No response from hand"}

            result = {
                "timestamp": time.time(),
                "fingers": {}
            }

            for i, name in enumerate(FINGER_NAMES):
                base_idx = 1 + i * 6
                if len(resp.data) >= base_idx + 5:
                    pos = (resp.data[base_idx] << 8) | resp.data[base_idx + 1]
                    current = (resp.data[base_idx + 2] << 8) | resp.data[base_idx + 3]
                    temp = resp.data[base_idx + 4]
                    fault = resp.data[base_idx + 5]

                    result["fingers"][name] = {
                        "position": pos,
                        "position_percent": round(pos / POS_MAX * 100, 1),
                        "current": current,
                        "temperature": temp,
                        "fault_code": fault,
                        "fault_description": self._decode_fault(fault)
                    }

            return result

    def _decode_fault(self, fault_code: int) -> str:
        """Decode fault code to description."""
        faults = {
            0x00: "No fault",
            0x01: "Overcurrent",
            0x02: "Overtemperature",
            0x04: "Position limit exceeded",
            0x08: "Communication timeout",
            0x10: "Motor fault",
            0x20: "Sensor fault",
        }

        if fault_code == 0:
            return "No fault"

        active = []
        for code, desc in faults.items():
            if code != 0 and fault_code & code:
                active.append(desc)

        return ", ".join(active) if active else f"Unknown fault ({fault_code})"

    def set_finger_position(self, finger: str, position: int,
                           speed: int = 255, force: int = 255) -> None:
        """Set position for a single finger."""
        self.require_connected()

        with self._lock:
            finger_id = FINGER_IDS.get(finger, 0)

            data = bytes([
                self.device_id,
                finger_id,
                (position >> 8) & 0xFF,
                position & 0xFF,
                speed,
                force,
                0x00,  # Position control mode
                0x00
            ])

            self._send_broadcast(CANCommand.FINGER_CONTROL, data)

    def set_all_fingers(self, positions: Dict[str, int], speed: int = 255) -> None:
        """Set positions for all fingers."""
        self.require_connected()

        with self._lock:
            # Build control data
            # Format: [device_id, control_byte, thumb_pos_h, thumb_pos_l, ...]
            data = [self.device_id, 0x00]  # control_byte: 0=position mode

            for name in FINGER_NAMES:
                pos = positions.get(name, POS_MAX)
                data.append((pos >> 8) & 0xFF)
                data.append(pos & 0xFF)

            # Pad to 8 bytes if needed
            while len(data) < 8:
                data.append(0)

            self._send_broadcast(CANCommand.HAND_CONTROL, bytes(data[:8]))

    def set_all_fingers_force(self, finger_data: Dict[str, Tuple[int, int, int]]) -> None:
        """Set force-controlled positions for all fingers."""
        self.require_connected()

        with self._lock:
            data = [self.device_id, 0x01]  # control_byte: 1=force mode

            for name in FINGER_NAMES:
                pos, speed, force = finger_data.get(name, (POS_MAX, 255, 255))
                data.append((pos >> 8) & 0xFF)
                data.append(pos & 0xFF)

            while len(data) < 8:
                data.append(0)

            self._send_broadcast(CANCommand.HAND_CONTROL, bytes(data[:8]))

    def set_finger_force(self, finger: str, force: int) -> None:
        """Set force control mode for a finger."""
        self.require_connected()

        with self._lock:
            finger_id = FINGER_IDS.get(finger, 0)

            data = bytes([
                self.device_id,
                finger_id,
                (force >> 8) & 0xFF,
                force & 0xFF,
                0x00,
                0x00,
                0x01,  # Force control mode
                0x00
            ])

            self._send_broadcast(CANCommand.FINGER_CONTROL, data)

    def set_finger_current(self, finger: str, current: int) -> None:
        """Set current control mode for a finger."""
        self.require_connected()

        with self._lock:
            finger_id = FINGER_IDS.get(finger, 0)

            data = bytes([
                self.device_id,
                finger_id,
                (current >> 8) & 0xFF,
                current & 0xFF,
                0x00,
                0x00,
                0x02,  # Current control mode
                0x00
            ])

            self._send_broadcast(CANCommand.FINGER_CONTROL, data)

    def get_temperatures(self) -> Dict[str, int]:
        """Get motor temperatures."""
        self.require_connected()

        with self._lock:
            data = bytes([self.device_id, 0x03, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00])
            resp = self._send_message(CANCommand.STATUS_QUERY, data)

            temps = {}
            if resp and len(resp.data) >= 6:
                for i, name in enumerate(FINGER_NAMES):
                    idx = 1 + i
                    if len(resp.data) > idx:
                        temps[name] = resp.data[idx]

            return temps

    def check_faults(self) -> Dict[str, Any]:
        """Check fault status."""
        self.require_connected()

        with self._lock:
            data = bytes([self.device_id, 0x04, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00])
            resp = self._send_message(CANCommand.STATUS_QUERY, data)

            faults = {}
            if resp and len(resp.data) >= 6:
                for i, name in enumerate(FINGER_NAMES):
                    idx = 1 + i
                    if len(resp.data) > idx:
                        fault_code = resp.data[idx]
                        faults[name] = {
                            "code": fault_code,
                            "description": self._decode_fault(fault_code),
                            "has_fault": fault_code != 0
                        }

            return faults

    def clear_faults(self) -> None:
        """Clear all faults."""
        self.require_connected()

        with self._lock:
            data = bytes([self.device_id, 0xFF, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00])
            self._send_broadcast(CANCommand.FAULT_CLEAR, data)
            time.sleep(0.1)  # Brief delay for processing

    def emergency_stop(self) -> None:
        """Emergency stop all motion."""
        self.require_connected()

        with self._lock:
            data = bytes([self.device_id, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00])
            self._send_broadcast(CANCommand.EMERGENCY_STOP, data)

    def set_control_mode(self, mode: str) -> None:
        """Set global control mode."""
        self.require_connected()

        mode_map = {"Position": 0, "Force": 1, "Current": 2}
        mode_val = mode_map.get(mode, 0)

        with self._lock:
            data = bytes([
                self.device_id,
                ParamID.CONTROL_MODE,
                mode_val,
                0x00, 0x00, 0x00, 0x00, 0x00
            ])
            self._send_broadcast(CANCommand.PARAM_SET, data)

    def set_device_id(self, new_id: int) -> None:
        """Change device ID."""
        self.require_connected()

        with self._lock:
            data = bytes([
                self.device_id,
                new_id,
                0x00, 0x00, 0x00, 0x00, 0x00, 0x00
            ])
            self._send_broadcast(CANCommand.DEVICE_ID_SET, data)

    def save_configuration(self) -> None:
        """Save configuration to non-volatile memory."""
        self.require_connected()

        with self._lock:
            data = bytes([self.device_id, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00])
            self._send_broadcast(CANCommand.SAVE_CONFIG, data)
