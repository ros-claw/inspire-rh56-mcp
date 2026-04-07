# CLAUDE.md

This file provides guidance to Claude Code when working with code in this repository.

## Project Overview

ROSClaw MCP Server for Inspire Robots RH56 Series Dexterous Hand.

- **Hardware**: Inspire Robots RH56DFX/RH56BFX 5-finger dexterous hand
- **Protocol**: CAN 2.0B (Extended Frame, 29-bit ID, 1 Mbps)
- **Control Modes**: Position, Force, Current
- **Documentation**: Based on 因时机器人仿人五指灵巧手--CAN增补协议V0.0.2cn.pdf

## Repository Structure

```
rosclaw-inspire-rh56-mcp/
├── src/
│   ├── inspire_rh56_mcp_server.py   # MCP server entry point (~400 lines)
│   └── inspire_rh56_bridge.py       # CAN protocol bridge (~350 lines)
├── tests/
│   └── test_inspire_rh56_bridge.py  # Unit tests
├── config/
│   └── mcp_config.json              # MCP client configuration
├── pyproject.toml                   # Package configuration
├── README.md                        # Full documentation
└── LICENSE                          # MIT License
```

## Development Commands

```bash
# Setup environment
uv venv --python 3.11
source .venv/bin/activate
uv pip install -e ".[dev]"

# Run tests
pytest -v                           # Run all tests
pytest -m "not hardware"            # Skip hardware tests
pytest --cov=src                    # With coverage

# Code quality
ruff check .                        # Lint
ruff check --fix .                  # Auto-fix lint errors
ruff format .                       # Format code
mypy src/                           # Type checking

# Run MCP server
python src/inspire_rh56_mcp_server.py
```

## CAN Protocol

### CAN ID Format (29-bit Extended Frame)

```
Bit 28-21: Command Type (8 bits)
Bit 20-14: Reserved (7 bits, 0)
Bit 13-7:  Target Device ID (7 bits, 1-127)
Bit 6-0:   Source Device ID (7 bits, 0=master)
```

### Command IDs

| Command | ID | Description |
|---------|-----|-------------|
| HAND_INFO | 0x50 | Query hand info |
| HAND_CONTROL | 0x51 | Control all fingers |
| FINGER_CONTROL | 0x52 | Control single finger |
| STATUS_QUERY | 0x53 | Query status |
| FAULT_CLEAR | 0x56 | Clear faults |
| EMERGENCY_STOP | 0x57 | Emergency stop |

### Response IDs

Responses use command ID + 0x80 (e.g., HAND_INFO 0x50 → Response 0xD0).

## Safety Constants

```python
POS_MIN = 0
POS_MAX = 65535      # 16-bit position
FORCE_MAX = 4095     # 12-bit force
CURRENT_MAX = 4095   # 12-bit current
TEMP_MAX_SAFE = 60   # °C warning
TEMP_CRITICAL = 80   # °C critical
```

## Hardware Setup

```bash
# Linux CAN interface setup
sudo modprobe can
sudo modprobe can_raw
sudo ip link set can0 up type can bitrate 1000000

# Verify
ip -details link show can0
candump can0  # Monitor CAN traffic
```

## Finger Control

### Position Convention
- `0` = Fully closed
- `65535` = Fully open
- `32768` = Middle position

### Control Modes
1. **Position**: Direct position control (0-65535)
2. **Force**: Force-limited position control (0-4095)
3. **Current**: Direct current/torque control (0-4095 mA)

## Testing Without Hardware

Tests use mocked CAN bus - no hardware required for unit tests:

```python
@patch('inspire_rh56_bridge.can.interface.Bus')
def test_mocked_connection(self, mock_bus_class):
    # Test without real hardware
```

## References

- 因时机器人仿人五指灵巧手--RH56用户手册V1.09cn_.pdf
- 因时机器人仿人五指灵巧手--CAN增补协议V0.0.2cn.pdf
- 因时机器人仿人五指灵巧手使用说明V0.0.2cn.pdf
- http://www.inspire-robots.com/
