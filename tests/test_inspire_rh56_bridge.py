"""
Unit tests for Inspire RH56 Bridge.

Tests the CAN protocol implementation without requiring actual hardware.
"""

import pytest
import sys
import os
from unittest.mock import Mock, patch, MagicMock

# Add src to path
sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src'))

from inspire_rh56_bridge import (
    RH56CANBridge,
    FINGER_NAMES,
    FINGER_IDS,
    JOINT_COUNT,
    POS_MIN,
    POS_MAX,
    FORCE_MIN,
    FORCE_MAX,
    CURRENT_MIN,
    CURRENT_MAX,
    TEMP_MAX_SAFE,
    TEMP_CRITICAL,
    BAUDRATE,
    CONTROL_MODES,
    CANCommand,
    _HAS_CAN,
)


class TestConstants:
    """Test constant values."""

    def test_finger_names(self):
        """Test finger name definitions."""
        assert FINGER_NAMES == ["Thumb", "Index", "Middle", "Ring", "Little"]
        assert len(FINGER_NAMES) == 5

    def test_finger_ids(self):
        """Test finger ID mapping."""
        assert FINGER_IDS["Thumb"] == 0
        assert FINGER_IDS["Index"] == 1
        assert FINGER_IDS["Middle"] == 2
        assert FINGER_IDS["Ring"] == 3
        assert FINGER_IDS["Little"] == 4

    def test_joint_count(self):
        """Test total joint count."""
        assert JOINT_COUNT == 11  # Thumb: 3, Others: 2 each

    def test_position_limits(self):
        """Test position value limits."""
        assert POS_MIN == 0
        assert POS_MAX == 65535

    def test_force_limits(self):
        """Test force value limits."""
        assert FORCE_MIN == 0
        assert FORCE_MAX == 4095

    def test_current_limits(self):
        """Test current value limits."""
        assert CURRENT_MIN == 0
        assert CURRENT_MAX == 4095

    def test_temperature_limits(self):
        """Test temperature safety limits."""
        assert TEMP_MAX_SAFE == 60
        assert TEMP_CRITICAL == 80

    def test_baudrate(self):
        """Test CAN baudrate."""
        assert BAUDRATE == 1000000  # 1 Mbps

    def test_control_modes(self):
        """Test control mode definitions."""
        assert CONTROL_MODES == ["Position", "Force", "Current"]


class TestRH56CANBridge:
    """Test RH56CANBridge class."""

    def setup_method(self):
        """Set up test fixtures."""
        self.bridge = RH56CANBridge()

    def test_initial_state(self):
        """Test initial bridge state."""
        assert not self.bridge.is_connected()
        assert self.bridge.interface == "can0"
        assert self.bridge.device_id == 1

    def test_build_can_id(self):
        """Test CAN ID construction."""
        # Test with default device ID
        can_id = self.bridge._build_can_id(0x50)
        # Expected: (0x50 << 21) | (1 << 7) | 0
        expected = (0x50 << 21) | (1 << 7)
        assert can_id == expected

        # Test with custom device ID
        can_id = self.bridge._build_can_id(0x51, target_id=5)
        expected = (0x51 << 21) | (5 << 7)
        assert can_id == expected

    def test_parse_can_id(self):
        """Test CAN ID parsing."""
        # Build then parse
        can_id = self.bridge._build_can_id(0x52, target_id=3, source_id=0)
        cmd, target, source = self.bridge._parse_can_id(can_id)

        assert cmd == 0x52
        assert target == 3
        assert source == 0

    def test_require_connected_raises(self):
        """Test that require_connected raises when not connected."""
        with pytest.raises(RuntimeError, match="Not connected"):
            self.bridge.require_connected()

    @pytest.mark.skipif(not _HAS_CAN, reason="python-can not installed")
    def test_connection_without_can_library(self):
        """Test connection behavior when CAN library is not available."""
        # This test requires mocking since we can't uninstall python-can
        pass

    def test_decode_fault_no_fault(self):
        """Test fault decoding for no fault."""
        desc = self.bridge._decode_fault(0x00)
        assert desc == "No fault"

    def test_decode_fault_single(self):
        """Test fault decoding for single fault."""
        desc = self.bridge._decode_fault(0x01)
        assert "Overcurrent" in desc

    def test_decode_fault_multiple(self):
        """Test fault decoding for multiple faults."""
        desc = self.bridge._decode_fault(0x03)  # 0x01 + 0x02
        assert "Overcurrent" in desc
        assert "Overtemperature" in desc

    def test_decode_fault_unknown(self):
        """Test fault decoding for unknown fault."""
        desc = self.bridge._decode_fault(0x80)
        assert "Unknown fault" in desc or "Unknown" in desc


class TestCANCommands:
    """Test CAN command definitions."""

    def test_hand_info_command(self):
        """Test HAND_INFO command value."""
        assert CANCommand.HAND_INFO == 0x50

    def test_hand_control_command(self):
        """Test HAND_CONTROL command value."""
        assert CANCommand.HAND_CONTROL == 0x51

    def test_finger_control_command(self):
        """Test FINGER_CONTROL command value."""
        assert CANCommand.FINGER_CONTROL == 0x52

    def test_status_query_command(self):
        """Test STATUS_QUERY command value."""
        assert CANCommand.STATUS_QUERY == 0x53

    def test_fault_clear_command(self):
        """Test FAULT_CLEAR command value."""
        assert CANCommand.FAULT_CLEAR == 0x56

    def test_emergency_stop_command(self):
        """Test EMERGENCY_STOP command value."""
        assert CANCommand.EMERGENCY_STOP == 0x57


class TestMockedConnection:
    """Test bridge with mocked CAN bus."""

    def setup_method(self):
        """Set up test fixtures with mocked CAN."""
        self.bridge = RH56CANBridge()

    @pytest.mark.skipif(not _HAS_CAN, reason="python-can not installed")
    @patch('inspire_rh56_bridge.can.interface.Bus')
    def test_mocked_connection(self, mock_bus_class):
        """Test connection with mocked CAN bus."""
        # Setup mock
        mock_bus = MagicMock()
        mock_bus_class.return_value = mock_bus

        # Create mock response for hand info query
        mock_response = MagicMock()
        mock_response.arbitration_id = (0x50 + 0x80) << 21  # Response ID
        mock_response.data = bytes([
            0x01,  # Model RH56DFX
            0x01,  # FW major
            0x09,  # FW minor
            0x00,  # FW patch
            0x0B,  # 11 joints
            0x12, 0x34, 0x56  # Serial
        ])

        mock_bus.recv.return_value = mock_response

        # Connect
        self.bridge.connect("can0", 1)

        assert self.bridge.is_connected()
        mock_bus_class.assert_called_once()

        # Disconnect
        self.bridge.disconnect()
        assert not self.bridge.is_connected()


class TestSafetyLimits:
    """Test safety limit constants."""

    def test_position_range(self):
        """Test that position range is valid."""
        assert POS_MAX > POS_MIN
        assert POS_MAX == 65535  # 16-bit max

    def test_force_range(self):
        """Test that force range is valid."""
        assert FORCE_MAX > FORCE_MIN
        assert FORCE_MAX == 4095  # 12-bit max

    def test_current_range(self):
        """Test that current range is valid."""
        assert CURRENT_MAX > CURRENT_MIN
        assert CURRENT_MAX == 4095  # 12-bit max

    def test_temperature_hierarchy(self):
        """Test temperature limit hierarchy."""
        assert TEMP_CRITICAL > TEMP_MAX_SAFE


if __name__ == "__main__":
    pytest.main([__file__, "-v"])
