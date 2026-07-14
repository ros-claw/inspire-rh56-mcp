"""
ROSClaw Inspire RH56 MCP Server

Inspire Robots RH56 Series Dexterous Hand MCP Server using CAN 2.0B Protocol.
Part of the ROSClaw Embodied Intelligence Operating System.

SDK Information:
    Name: Inspire RH56 Series Dexterous Hand SDK
    Version: V1.09 (User Manual), V0.0.2 (CAN Protocol)
    Protocol: CAN 2.0B (Extended Frame, 29-bit ID)
    Baudrate: 1 Mbps
    Source: http://www.inspire-robots.com/
    Documentation: RH56 User Manual V1.09, CAN Protocol V0.0.2
    License: Proprietary (Hardware Purchase)

Hardware: Inspire Robots RH56 Series Dexterous Hand
    Models: RH56DFX (standard), RH56BFX (with tactile sensors)
    Fingers: 5 (Thumb, Index, Middle, Ring, Little)
    Joints: 11 total (Thumb: 3 DOF, Others: 2 DOF each)
    Communication: CAN 2.0B, 1Mbps
    Control Modes: Position, Force, Current
    Position Range: 0-65535 (16-bit)
    Force Range: 0-4095 (12-bit)
    Current Range: 0-4095 (12-bit)

Features:
- Direct CAN bus communication
- Individual finger control
- Position/Force/Current control modes
- Real-time status feedback
- Temperature monitoring
- Fault detection and reporting

Safety Notice:
    This server controls a dexterous robotic hand. Always ensure:
    - Fingers have clearance to move without collision
    - Force limits are appropriate for objects being grasped
    - Emergency stop procedures are in place
    - Temperature limits are monitored

References:
- 因时机器人仿人五指灵巧手--RH56用户手册V1.09cn_.pdf
- 因时机器人仿人五指灵巧手--CAN增补协议V0.0.2cn.pdf
- 因时机器人仿人五指灵巧手使用说明V0.0.2cn.pdf

Generated: 2026-04-07
"""

from __future__ import annotations

import json
import sys
import os
import time
from typing import Optional, List, Dict, Any
from enum import IntEnum
from dataclasses import dataclass

sys.path.insert(0, os.path.dirname(__file__))

from mcp.server.fastmcp import FastMCP
from inspire_rh56_bridge import (
    RH56CANBridge, _HAS_CAN,
    FINGER_NAMES, JOINT_COUNT, CONTROL_MODES,
    POS_MIN, POS_MAX, FORCE_MIN, FORCE_MAX, CURRENT_MIN, CURRENT_MAX,
    TEMP_MAX_SAFE, TEMP_CRITICAL, BAUDRATE,
)

try:
    from inspire_rh56_modbus import (
        RH56ModbusBridge,
        DOF_NAMES as MODBUS_DOF_NAMES,
    )

    _HAS_MODBUS = True
except Exception:  # pragma: no cover
    _HAS_MODBUS = False
    MODBUS_DOF_NAMES = []

# SDK Metadata
SDK_METADATA = {
    "name": "Inspire RH56 Dexterous Hand SDK",
    "version": "V1.09 (Manual) / V0.0.2 (CAN Protocol)",
    "protocol": "CAN 2.0B",
    "baudrate": 1000000,
    "frame_type": "Extended Frame (29-bit ID)",
    "source_url": "http://www.inspire-robots.com/",
    "documentation": [
        "因时机器人仿人五指灵巧手--RH56用户手册V1.09cn_.pdf",
        "因时机器人仿人五指灵巧手--CAN增补协议V0.0.2cn.pdf",
        "因时机器人仿人五指灵巧手使用说明V0.0.2cn.pdf",
    ],
    "license": "Proprietary (Hardware Purchase)",
    "hardware_models": ["RH56DFX", "RH56BFX", "RH56DFX-2R (with wrist)"],
    "fingers": ["Thumb", "Index", "Middle", "Ring", "Little"],
    "total_joints": 11,
    "control_modes": ["Position", "Force", "Current"],
    "generated_at": "2026-04-07",
}

mcp = FastMCP("rosclaw-inspire-rh56")
_bridge: Optional[RH56CANBridge] = None
_modbus_bridge: Optional[RH56ModbusBridge] = None


def _get_bridge() -> RH56CANBridge:
    global _bridge
    if _bridge is None:
        _bridge = RH56CANBridge()
    return _bridge


def _get_modbus_bridge() -> RH56ModbusBridge:
    global _modbus_bridge
    if _modbus_bridge is None:
        _modbus_bridge = RH56ModbusBridge()
    return _modbus_bridge


# --- Connection ---

@mcp.tool()
def connect_hand(interface: str = "can0", device_id: int = 1) -> str:
    """Connect to RH56 dexterous hand via CAN bus.

    Args:
        interface: CAN interface name (default: can0)
        device_id: Hand device ID on CAN bus (default: 1)

    Returns:
        Connection status message
    """
    b = _get_bridge()
    if b.is_connected():
        return f"Already connected to hand on {b.interface}. Call disconnect_hand first."
    try:
        b.connect(interface, device_id)
        info = b.get_hand_info()
        return (f"Connected to RH56 hand on {interface} (ID: {device_id}). "
                f"Model: {info.get('model', 'Unknown')}, "
                f"Firmware: {info.get('firmware', 'Unknown')}")
    except Exception as e:
        return f"Connection failed: {e}"


@mcp.tool()
def disconnect_hand() -> str:
    """Disconnect from the hand and release CAN interface.

    Returns:
        Disconnection status message
    """
    b = _get_bridge()
    if not b.is_connected():
        return "Not connected."
    b.disconnect()
    return "Disconnected from hand."


@mcp.tool()
def get_sdk_info() -> str:
    """Get SDK metadata and version information.

    Returns:
        JSON string with SDK metadata including version,
        protocol details, and supported hardware.
    """
    return json.dumps(SDK_METADATA, indent=2, ensure_ascii=False)


# --- Hand Information ---

@mcp.tool()
def get_hand_info() -> str:
    """Get hand hardware information.

    Returns:
        JSON with model, firmware version, serial number
    """
    b = _get_bridge()
    b.require_connected()
    info = b.get_hand_info()
    return json.dumps(info, indent=2, ensure_ascii=False)


@mcp.tool()
def get_finger_status(finger: Optional[str] = None) -> str:
    """Get status of all fingers or a specific finger.

    Args:
        finger: Finger name (Thumb, Index, Middle, Ring, Little) or None for all

    Returns:
        JSON with position, current, temperature, and fault status
    """
    b = _get_bridge()
    b.require_connected()

    if finger and finger not in FINGER_NAMES:
        return f"Invalid finger name. Choose from: {', '.join(FINGER_NAMES)}"

    status = b.get_finger_status(finger)
    return json.dumps(status, indent=2, ensure_ascii=False)


@mcp.tool()
def get_joint_positions() -> str:
    """Get current joint positions for all fingers.

    Returns:
        JSON with joint positions in raw values (0-65535)
    """
    b = _get_bridge()
    b.require_connected()
    positions = b.get_joint_positions()
    return json.dumps({
        "positions": positions,
        "unit": "raw (0-65535)",
        "note": "65535 = fully open, 0 = fully closed (typical)"
    }, indent=2, ensure_ascii=False)


@mcp.tool()
def get_sensor_data() -> str:
    """Get all sensor data including position, current, temperature.

    Returns:
        JSON with complete sensor readings
    """
    b = _get_bridge()
    b.require_connected()
    data = b.get_sensor_data()
    return json.dumps(data, indent=2, ensure_ascii=False)


# --- Finger Control ---

@mcp.tool()
def set_finger_position(
    finger: str,
    position: int,
    speed: int = 255,
    force: int = 255
) -> str:
    """Set position for a single finger.

    Args:
        finger: Finger name (Thumb, Index, Middle, Ring, Little)
        position: Target position (0-65535, typically 0=closed, 65535=open)
        speed: Movement speed (0-255, 255=max)
        force: Force limit (0-255, 255=max)

    Returns:
        Command execution status

    Safety:
        - Ensure finger has clearance to move
        - Position 0 typically means fully closed
        - Position 65535 typically means fully open
    """
    b = _get_bridge()
    b.require_connected()

    if finger not in FINGER_NAMES:
        return f"Invalid finger. Choose from: {', '.join(FINGER_NAMES)}"

    # Validate inputs
    if not (POS_MIN <= position <= POS_MAX):
        return f"Position must be between {POS_MIN} and {POS_MAX}"
    if not (0 <= speed <= 255):
        return "Speed must be between 0 and 255"
    if not (0 <= force <= 255):
        return "Force must be between 0 and 255"

    try:
        b.set_finger_position(finger, position, speed, force)
        return f"Set {finger} finger to position {position} (speed={speed}, force={force})"
    except Exception as e:
        return f"Failed to set finger position: {e}"


@mcp.tool()
def set_finger_force(finger: str, force: int) -> str:
    """Set force control mode for a finger.

    Args:
        finger: Finger name (Thumb, Index, Middle, Ring, Little)
        force: Target force (0-4095)

    Returns:
        Command execution status

    Safety:
        - Start with low force values for delicate objects
        - Max force can damage objects or the hand itself
        - Monitor current consumption
    """
    b = _get_bridge()
    b.require_connected()

    if finger not in FINGER_NAMES:
        return f"Invalid finger. Choose from: {', '.join(FINGER_NAMES)}"

    if not (FORCE_MIN <= force <= FORCE_MAX):
        return f"Force must be between {FORCE_MIN} and {FORCE_MAX}"

    try:
        b.set_finger_force(finger, force)
        return f"Set {finger} finger to force mode, target={force}"
    except Exception as e:
        return f"Failed to set finger force: {e}"


@mcp.tool()
def set_finger_current(finger: str, current: int) -> str:
    """Set current control mode for a finger.

    Args:
        finger: Finger name (Thumb, Index, Middle, Ring, Little)
        current: Target current (0-4095, represents mA)

    Returns:
        Command execution status

    Safety:
        - Current mode provides direct torque control
        - High current can overheat motors
        - Monitor temperature
    """
    b = _get_bridge()
    b.require_connected()

    if finger not in FINGER_NAMES:
        return f"Invalid finger. Choose from: {', '.join(FINGER_NAMES)}"

    if not (CURRENT_MIN <= current <= CURRENT_MAX):
        return f"Current must be between {CURRENT_MIN} and {CURRENT_MAX}"

    try:
        b.set_finger_current(finger, current)
        return f"Set {finger} finger to current mode, target={current}mA"
    except Exception as e:
        return f"Failed to set finger current: {e}"


@mcp.tool()
def set_all_fingers(
    thumb: int,
    index: int,
    middle: int,
    ring: int,
    little: int,
    speed: int = 255
) -> str:
    """Set positions for all five fingers simultaneously.

    Args:
        thumb: Thumb position (0-65535)
        index: Index finger position (0-65535)
        middle: Middle finger position (0-65535)
        ring: Ring finger position (0-65535)
        little: Little finger position (0-65535)
        speed: Movement speed for all fingers (0-255)

    Returns:
        Command execution status

    Safety:
        - Ensure all fingers have clearance
        - Use conservative speed for coordinated motion
    """
    b = _get_bridge()
    b.require_connected()

    positions = {
        "Thumb": thumb,
        "Index": index,
        "Middle": middle,
        "Ring": ring,
        "Little": little,
    }

    # Validate all positions
    for name, pos in positions.items():
        if not (POS_MIN <= pos <= POS_MAX):
            return f"{name} position must be between {POS_MIN} and {POS_MAX}"

    if not (0 <= speed <= 255):
        return "Speed must be between 0 and 255"

    try:
        b.set_all_fingers(positions, speed)
        return f"Set all fingers: Thumb={thumb}, Index={index}, Middle={middle}, Ring={ring}, Little={little}"
    except Exception as e:
        return f"Failed to set finger positions: {e}"


# --- Predefined Grasps ---

@mcp.tool()
def grasp_open(speed: int = 255) -> str:
    """Open all fingers (release grasp).

    Args:
        speed: Movement speed (0-255)

    Returns:
        Command execution status
    """
    b = _get_bridge()
    b.require_connected()

    try:
        b.set_all_fingers({
            "Thumb": POS_MAX,
            "Index": POS_MAX,
            "Middle": POS_MAX,
            "Ring": POS_MAX,
            "Little": POS_MAX,
        }, speed)
        return f"Opening all fingers (speed={speed})"
    except Exception as e:
        return f"Failed to open hand: {e}"


@mcp.tool()
def grasp_close(speed: int = 255, force: int = 255) -> str:
    """Close all fingers (power grasp).

    Args:
        speed: Movement speed (0-255)
        force: Force limit (0-255)

    Returns:
        Command execution status

    Safety:
        - Ensure no objects obstruct finger closure
        - Use appropriate force for the object
    """
    b = _get_bridge()
    b.require_connected()

    try:
        b.set_all_fingers_force({
            "Thumb": (POS_MIN, speed, force),
            "Index": (POS_MIN, speed, force),
            "Middle": (POS_MIN, speed, force),
            "Ring": (POS_MIN, speed, force),
            "Little": (POS_MIN, speed, force),
        })
        return f"Closing all fingers (speed={speed}, force={force})"
    except Exception as e:
        return f"Failed to close hand: {e}"


@mcp.tool()
def grasp_pinch(speed: int = 255) -> str:
    """Pinch grasp using thumb and index finger.

    Args:
        speed: Movement speed (0-255)

    Returns:
        Command execution status
    """
    b = _get_bridge()
    b.require_connected()

    try:
        # Open middle, ring, little; close thumb and index for pinch
        b.set_all_fingers({
            "Thumb": POS_MIN,
            "Index": POS_MIN,
            "Middle": POS_MAX,
            "Ring": POS_MAX,
            "Little": POS_MAX,
        }, speed)
        return f"Pinch grasp: thumb and index closed, others open (speed={speed})"
    except Exception as e:
        return f"Failed to set pinch grasp: {e}"


@mcp.tool()
def grasp_cylindrical(speed: int = 255) -> str:
    """Cylindrical grasp (wrap fingers around object).

    Args:
        speed: Movement speed (0-255)

    Returns:
        Command execution status
    """
    b = _get_bridge()
    b.require_connected()

    try:
        # All fingers wrap around, thumb opposes
        b.set_all_fingers({
            "Thumb": POS_MIN,
            "Index": POS_MIN,
            "Middle": POS_MIN,
            "Ring": POS_MIN,
            "Little": POS_MIN,
        }, speed)
        return f"Cylindrical grasp: all fingers closed (speed={speed})"
    except Exception as e:
        return f"Failed to set cylindrical grasp: {e}"


@mcp.tool()
def grasp_spherical(speed: int = 255) -> str:
    """Spherical grasp (for round objects).

    Args:
        speed: Movement speed (0-255)

    Returns:
        Command execution status
    """
    b = _get_bridge()
    b.require_connected()

    try:
        # Thumb and fingers wrap around sphere
        # Using intermediate positions for more natural grasp
        b.set_all_fingers({
            "Thumb": 20000,      # Partially closed
            "Index": 15000,
            "Middle": 15000,
            "Ring": 15000,
            "Little": 15000,
        }, speed)
        return f"Spherical grasp: fingers positioned for round object (speed={speed})"
    except Exception as e:
        return f"Failed to set spherical grasp: {e}"


# --- Safety and Faults ---

@mcp.tool()
def check_faults() -> str:
    """Check for any fault conditions.

    Returns:
        JSON with fault status for each finger
    """
    b = _get_bridge()
    b.require_connected()

    faults = b.check_faults()
    return json.dumps(faults, indent=2, ensure_ascii=False)


@mcp.tool()
def clear_faults() -> str:
    """Clear all fault conditions.

    Returns:
        Command execution status
    """
    b = _get_bridge()
    b.require_connected()

    try:
        b.clear_faults()
        return "All faults cleared"
    except Exception as e:
        return f"Failed to clear faults: {e}"


@mcp.tool()
def check_temperature() -> str:
    """Check motor temperatures.

    Returns:
        JSON with temperature readings and warnings
    """
    b = _get_bridge()
    b.require_connected()

    temps = b.get_temperatures()

    # Add warnings
    warnings = []
    for joint, temp in temps.items():
        if temp > TEMP_CRITICAL:
            warnings.append(f"CRITICAL: {joint} at {temp}°C - STOP OPERATION")
        elif temp > TEMP_MAX_SAFE:
            warnings.append(f"WARNING: {joint} at {temp}°C - Reduce load")

    result = {
        "temperatures": temps,
        "max_safe": TEMP_MAX_SAFE,
        "critical": TEMP_CRITICAL,
        "warnings": warnings,
        "status": "CRITICAL" if any(t > TEMP_CRITICAL for t in temps.values()) else
                  "WARNING" if any(t > TEMP_MAX_SAFE for t in temps.values()) else "OK"
    }

    return json.dumps(result, indent=2, ensure_ascii=False)


@mcp.tool()
def emergency_stop() -> str:
    """Emergency stop - immediately stop all motion.

    Returns:
        Command execution status

    Safety:
        - Stops all finger motion immediately
        - Maintains current position
        - Use in emergency situations only
    """
    b = _get_bridge()
    b.require_connected()

    try:
        b.emergency_stop()
        return "EMERGENCY STOP ACTIVATED - All motion halted"
    except Exception as e:
        return f"Failed to execute emergency stop: {e}"


@mcp.tool()
def set_control_mode(mode: str) -> str:
    """Set global control mode for the hand.

    Args:
        mode: Control mode (Position, Force, Current)

    Returns:
        Command execution status
    """
    b = _get_bridge()
    b.require_connected()

    if mode not in CONTROL_MODES:
        return f"Invalid mode. Choose from: {', '.join(CONTROL_MODES)}"

    try:
        b.set_control_mode(mode)
        return f"Control mode set to: {mode}"
    except Exception as e:
        return f"Failed to set control mode: {e}"


# --- Configuration ---

@mcp.tool()
def set_device_id(new_id: int) -> str:
    """Change the CAN device ID of the hand.

    Args:
        new_id: New device ID (1-127)

    Returns:
        Command execution status

    Note:
        - Device ID is stored in non-volatile memory
        - Reconnect with new ID after change
    """
    b = _get_bridge()
    b.require_connected()

    if not (1 <= new_id <= 127):
        return "Device ID must be between 1 and 127"

    try:
        b.set_device_id(new_id)
        return f"Device ID changed to {new_id}. Reconnect with new ID."
    except Exception as e:
        return f"Failed to set device ID: {e}"


@mcp.tool()
def save_configuration() -> str:
    """Save current configuration to non-volatile memory.

    Returns:
        Command execution status
    """
    b = _get_bridge()
    b.require_connected()

    try:
        b.save_configuration()
        return "Configuration saved to non-volatile memory"
    except Exception as e:
        return f"Failed to save configuration: {e}"


# --- Resources ---

@mcp.resource("hand://status")
def get_hand_status_resource() -> str:
    """Get complete hand status for monitoring."""
    b = _get_bridge()
    if not b.is_connected():
        return json.dumps({"error": "Not connected"}, ensure_ascii=False)

    return json.dumps({
        "connected": True,
        "interface": b.interface,
        "device_id": b.device_id,
        "fingers": b.get_finger_status(),
        "temperatures": b.get_temperatures(),
        "faults": b.check_faults(),
    }, indent=2, ensure_ascii=False)


@mcp.resource("hand://connection")
def get_connection_resource() -> str:
    """Get connection status."""
    b = _get_bridge()
    return json.dumps({
        "connected": b.is_connected(),
        "interface": b.interface if b.is_connected() else None,
        "device_id": b.device_id if b.is_connected() else None,
    }, indent=2, ensure_ascii=False)


@mcp.resource("hand://sdk_info")
def get_sdk_info_resource() -> str:
    """Get SDK metadata."""
    return json.dumps(SDK_METADATA, indent=2, ensure_ascii=False)


@mcp.resource("hand://safety_limits")
def get_safety_limits_resource() -> str:
    """Get safety limits and constraints."""
    return json.dumps({
        "position": {"min": POS_MIN, "max": POS_MAX, "unit": "raw (16-bit)"},
        "force": {"min": FORCE_MIN, "max": FORCE_MAX, "unit": "raw (12-bit)"},
        "current": {"min": CURRENT_MIN, "max": CURRENT_MAX, "unit": "raw (12-bit)"},
        "temperature": {
            "max_safe": TEMP_MAX_SAFE,
            "critical": TEMP_CRITICAL,
            "unit": "°C"
        },
        "speed": {"min": 0, "max": 255, "unit": "arbitrary"},
        "fingers": FINGER_NAMES,
        "joints_per_finger": {"Thumb": 3, "Index": 2, "Middle": 2, "Ring": 2, "Little": 2},
        "total_joints": JOINT_COUNT,
    }, indent=2, ensure_ascii=False)


# --- Modbus RTU / RS485 tools ---

@mcp.tool()
def connect_hand_modbus(
    port: str = "/dev/ttyUSB0",
    device_id: int = 2,
    baudrate: int = 115200,
    timeout_s: float = 0.2,
) -> str:
    """Connect to RH56 dexterous hand via RS485 / Modbus RTU.

    Args:
        port: Serial port (default: /dev/ttyUSB0)
        device_id: Modbus slave id (default: 2)
        baudrate: Serial baudrate (default: 115200)
        timeout_s: Read timeout in seconds (default: 0.2)

    Returns:
        Connection status message
    """
    if not _HAS_MODBUS:
        return "Modbus support not available. Install pyserial and ensure inspire_rh56_modbus.py is present."
    b = _get_modbus_bridge()
    if b.is_connected():
        return f"Already connected to Modbus hand on {port}. Call disconnect_hand_modbus first."
    try:
        b.connect(port=port, device_id=device_id, baudrate=baudrate, timeout_s=timeout_s)
        return f"Connected to RH56 hand on {port} (Modbus slave id: {device_id}, baudrate: {baudrate})."
    except Exception as e:
        return f"Modbus connection failed: {e}"


@mcp.tool()
def disconnect_hand_modbus() -> str:
    """Disconnect from the Modbus hand and release the serial port."""
    b = _get_modbus_bridge()
    if not b.is_connected():
        return "Modbus hand not connected."
    b.disconnect()
    return "Disconnected from Modbus hand."


@mcp.tool()
def get_force_actual_modbus() -> str:
    """Read signed FORCE_ACT for all 6 DOFs over Modbus.

    FORCE_ACT is the primary static contact signal for the RH56 v2.1
    force-closed-loop pipeline. Values are in grams-force.
    """
    b = _get_modbus_bridge()
    try:
        b.require_connected()
        forces = b.get_force_actual()
        return json.dumps({"force_actual_g": forces, "unit": "grams-force"}, indent=2, ensure_ascii=False)
    except Exception as e:
        return f"Failed to read FORCE_ACT: {e}"


@mcp.tool()
def get_status_modbus() -> str:
    """Read STATUS register for all 6 DOFs over Modbus."""
    b = _get_modbus_bridge()
    try:
        b.require_connected()
        status = b.get_status()
        return json.dumps({"status": status}, indent=2, ensure_ascii=False)
    except Exception as e:
        return f"Failed to read STATUS: {e}"


@mcp.tool()
def get_error_modbus() -> str:
    """Read ERROR register for all 6 DOFs over Modbus."""
    b = _get_modbus_bridge()
    try:
        b.require_connected()
        error = b.get_error()
        return json.dumps({"error": error}, indent=2, ensure_ascii=False)
    except Exception as e:
        return f"Failed to read ERROR: {e}"


@mcp.tool()
def get_temperature_modbus() -> str:
    """Read motor temperature for all 6 DOFs over Modbus."""
    b = _get_modbus_bridge()
    try:
        b.require_connected()
        temps = b.get_temperature()
        return json.dumps({"temperature_c": temps}, indent=2, ensure_ascii=False)
    except Exception as e:
        return f"Failed to read TEMP: {e}"


@mcp.tool()
def get_full_state_modbus() -> str:
    """Read angle, force, current, status, error, and temperature over Modbus."""
    b = _get_modbus_bridge()
    try:
        b.require_connected()
        state = b.get_full_state()
        return json.dumps(state, indent=2, ensure_ascii=False)
    except Exception as e:
        return f"Failed to read full state: {e}"


@mcp.tool()
def set_hand_angles_modbus(
    little: int = 0,
    ring: int = 0,
    middle: int = 0,
    index: int = 0,
    thumb: int = 0,
    thumb_rot: int = 0,
    speed: int = 200,
    force: int = 300,
) -> str:
    """Set target angles for all 6 DOFs over Modbus.

    Args:
        little, ring, middle, index, thumb, thumb_rot: Target angles (0-2000,
            where 0 = closed/bent and 2000 = open/extended)
        speed: Movement speed (0-1000)
        force: Force threshold (0-1000)

    Returns:
        Command status
    """
    b = _get_modbus_bridge()
    try:
        b.require_connected()
        angles = {
            "little": little,
            "ring": ring,
            "middle": middle,
            "index": index,
            "thumb": thumb,
            "thumb_rot": thumb_rot,
        }
        b.set_speeds({name: speed for name in MODBUS_DOF_NAMES})
        time.sleep(0.02)
        b.set_forces({name: force for name in MODBUS_DOF_NAMES})
        time.sleep(0.02)
        b.set_angles(angles)
        return f"Set Modbus hand angles: {angles} (speed={speed}, force={force})"
    except Exception as e:
        return f"Failed to set angles: {e}"


@mcp.tool()
def clear_error_modbus() -> str:
    """Clear errors on the Modbus hand."""
    b = _get_modbus_bridge()
    try:
        b.require_connected()
        b.clear_error()
        return "Modbus hand errors cleared."
    except Exception as e:
        return f"Failed to clear errors: {e}"


@mcp.tool()
def get_hand_serial_health_modbus() -> str:
    """Return Modbus/RS485 serial health (connection, port, last error).

    Useful after an EIO fault to check whether the FTDI/USB-serial adapter has
    recovered without re-opening the connection.
    """
    b = _get_modbus_bridge()
    return json.dumps(b.health, indent=2, ensure_ascii=False)


# --- Main ---

if __name__ == "__main__":
    mcp.run()
