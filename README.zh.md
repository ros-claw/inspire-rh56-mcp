# rosclaw-inspire-rh56-mcp

[English](./README.md) | **中文**

ROSClaw MCP Server for **因时机器人 RH56 系列仿人五指灵巧手** 使用 CAN 2.0B 协议。

Part of the [ROSClaw](https://github.com/ros-claw) Embodied Intelligence Operating System。

## 概述

This MCP server enables LLM agents to control the Inspire Robots RH56 dexterous five-finger hand through the Model Context Protocol. It provides direct CAN bus communication for real-time finger control。

```
LLM Agent  ──MCP──►  rosclaw-inspire-rh56-mcp  ──CAN──►  RH56 Hand
```

## SDK 信息

| 属性 | 值 |
|----------|-------|
| **SDK 名称** | Inspire RH56 Dexterous Hand SDK |
| **SDK 版本** | V1.09 (用户手册) / V0.0.2 (CAN 协议) |
| **协议** | CAN 2.0B (扩展帧, 29-bit ID) |
| **波特率** | 1 Mbps |
| **来源** | [Inspire Robots](http://www.inspire-robots.com/) |
| **文档** | 见下方参考 |
| **许可证** | 专有 (硬件购买) |
| **生成日期** | 2026-04-07 |

## 硬件规格

| 规格 | 值 |
|--------------|-------|
| **型号** | RH56DFX (标准), RH56BFX (触觉), RH56DFX-2R (带手腕) |
| **手指** | 5 (拇指、食指、中指、无名指、小指) |
| **总关节数** | 11 |
| **拇指关节** | 3 DOF |
| **其他手指** | 2 DOF each |
| **通信** | CAN 2.0B, 1 Mbps |
| **控制模式** | 位置、力、电流 |
| **位置范围** | 0-65535 (16-bit) |
| **力范围** | 0-4095 (12-bit) |
| **电流范围** | 0-4095 (12-bit, 代表 mA) |

### 手指配置

| 手指 | 关节 | 描述 |
|--------|--------|-------------|
| **拇指** | 3 | 基部旋转、近端、远端 |
| **食指** | 2 | 近端、远端 |
| **中指** | 2 | 近端、远端 |
| **无名指** | 2 | 近端、远端 |
| **小指** | 2 | 近端、远端 |

### 位置约定

| 值 | 典型含义 |
|-------|-----------------|
| **0** | 完全闭合 |
| **65535** | 完全张开 |
| **32768** | 中间位置 |

*注意: 实际机械限制可能因手指而异*

## 功能特性

| 类别 | 工具 |
|----------|-------|
| 连接 | `connect_hand`, `disconnect_hand` |
| 手部信息 | `get_hand_info`, `get_finger_status`, `get_joint_positions` |
| 传感器数据 | `get_sensor_data`, `check_temperature` |
| 手指控制 | `set_finger_position`, `set_finger_force`, `set_finger_current` |
| 协调控制 | `set_all_fingers` |
| 预定义抓取 | `grasp_open`, `grasp_close`, `grasp_pinch`, `grasp_cylindrical`, `grasp_spherical` |
| 安全 | `check_faults`, `clear_faults`, `emergency_stop`, `check_temperature` |
| 配置 | `set_control_mode`, `set_device_id`, `save_configuration` |
| **SDK 信息** | `get_sdk_info` |

**MCP 资源**: `hand://status`, `hand://connection`, `hand://sdk_info`, `hand://safety_limits`

## 快速开始

### 前提条件

```bash
# 安装 python-can 用于 CAN 总线通信
pip install python-can mcp

# 设置 CAN 接口 (Linux)
sudo ip link set can0 up type can bitrate 1000000
```

### 运行 MCP Server

```bash
# 运行 MCP server
python src/inspire_rh56_mcp_server.py

# 或使用 uv
uv venv --python 3.11
source .venv/bin/activate
uv pip install python-can mcp
python src/inspire_rh56_mcp_server.py
```

## Claude Desktop 配置

添加到 `claude_desktop_config.json`:

```json
{
  "mcpServers": {
    "rosclaw-inspire-rh56": {
      "command": "python",
      "args": ["/path/to/rosclaw-inspire-rh56-mcp/src/inspire_rh56_mcp_server.py"],
      "transportType": "stdio",
      "description": "Inspire RH56 Dexterous Hand via CAN",
      "sdk_version": "V1.09",
      "sdk_source": "http://www.inspire-robots.com/"
    }
  }
}
```

## LLM 使用示例

### 基本连接和手指控制

```
用户: 连接到 RH56 手部并将食指移动到半开位置。

LLM 调用:
1. connect_hand("can0", 1)
2. set_finger_position("Index", 32768, speed=200, force=200)
```

### 预定义抓取

```
用户: 执行捏取抓取以拾取小物体。

LLM 调用:
1. connect_hand("can0", 1)
2. grasp_pinch(speed=150)
3. get_finger_status()  # 验证抓取
```

### 精细物体的力控制

```
用户: 使用力控制轻柔地抓取易碎物体。

LLM 调用:
1. connect_hand("can0", 1)
2. set_control_mode("Force")
3. set_all_fingers({
       "Thumb": 10000,
       "Index": 10000,
       "Middle": 10000,
       "Ring": 10000,
       "Little": 10000
   }, speed=100)
4. set_finger_force("Thumb", 500)    # 低力
5. set_finger_force("Index", 500)
```

### 安全监控

```
用户: 检查手部是否安全运行。

LLM 调用:
1. connect_hand("can0", 1)
2. check_temperature()  # 检查过热
3. check_faults()       # 检查任何故障
4. get_sensor_data()    # 完整诊断
```

## 安全信息

**警告:** This MCP server controls a dexterous robotic hand. Improper use can cause:
- 设备损坏
- 抓取物体损坏
- 机械磨损

### 安全特性

| 特性 | 描述 |
|---------|-------------|
| **位置限制** | 强制执行 0-65535 |
| **力限制** | 0-4095 带可配置最大值 |
| **电流限制** | 0-4095 带过温保护 |
| **温度监控** | 60°C 自动警告, 80°C 临界 |
| **故障检测** | 过流、过温、位置限制 |
| **紧急停止** | 立即停止所有运动 |

### 安全级别

| 级别 | 颜色 | 描述 | 示例 |
|-------|-------|-------------|---------|
| **CRITICAL** | 🔴 | 立即危险 | 过温 >80°C, 过流 |
| **HIGH** | 🟠 | 潜在损坏 | 温度 >60°C, 过大力量 |
| **MEDIUM** | 🟡 | 需要注意 | 高速运动, 力控制激活 |
| **LOW** | 🟢 | 信息提示 | 正常运行 |

### 紧急程序

1. **立即停止**: 调用 `emergency_stop()` 或关闭 CAN 接口电源
2. **故障恢复**: 检查 `check_faults()`, 然后 `clear_faults()`
3. **过热**: 停止操作, 允许冷却, 检查 `check_temperature()`

## 错误处理

### 错误代码

| 代码 | 名称 | 严重级别 | 描述 |
|------|------|----------|-------------|
| -1 | CONNECTION_FAILED | 🟠 error | CAN 接口不可用 |
| -2 | TIMEOUT | 🟠 error | 手部无响应 |
| -3 | INVALID_PARAMETER | 🟠 error | 无效的手指名称或位置 |
| -4 | SAFETY_VIOLATION | 🔴 critical | 位置/力/电流超出限制 |
| -5 | FAULT_ACTIVE | 🟠 error | 手部有活动故障 |
| -6 | NOT_INITIALIZED | 🟠 error | 未连接到手部 |

### 故障代码

| 代码 | 描述 | 操作 |
|------|-------------|--------|
| 0x00 | 无故障 | 无 |
| 0x01 | 过流 | 减少负载, 检查阻塞 |
| 0x02 | 过温 | 允许冷却, 降低占空比 |
| 0x04 | 位置限制超出 | 重新校准, 检查机械 |
| 0x08 | 通信超时 | 检查 CAN 线路, 重试 |
| 0x10 | 电机故障 | 电源循环, 检查电机 |
| 0x20 | 传感器故障 | 联系制造商 |

### 故障排除

| 问题 | 可能原因 | 解决方案 |
|-------|---------------|----------|
| 连接失败 | CAN 接口关闭 | `sudo ip link set can0 up` |
| 连接失败 | 错误的设备 ID | 检查手部拨码开关 |
| 无响应 | 错误的波特率 | 验证 1 Mbps 设置 |
| 运动抖动 | 速度不足 | 增加速度参数 |
| 抓取无力 | 力限制太低 | 增加力参数 |
| 过热 | 占空比过大 | 添加冷却, 降低速度 |

## 硬件要求

- **因时机器人 RH56 手部**: RH56DFX 或 RH56BFX
- **CAN 接口**: USB-CAN 适配器 (如 Peak PCAN, Kvaser, 或兼容 SocketCAN)
- **电源**: 24V DC, 最小 5A
- **通信**: 带 120Ω 终端的 CAN 总线电缆

### 接线

```
PC/USB-CAN 适配器          RH56 手部控制器
     │                              │
     └──────── CAN_H ───────────────┤
     └──────── CAN_L ───────────────┤
     └──────── GND ─────────────────┘

电源 (24V DC)
     │
     ├─────── 24V ──────────────── 手部电源
     └─────── GND ────────────────┘
```

### CAN 设置 (Linux)

```bash
# 加载 CAN 内核模块
sudo modprobe can
sudo modprobe can_raw

# 启动 CAN 接口
sudo ip link set can0 up type can bitrate 1000000

# 验证
ip -details link show can0

# 查看 CAN 流量 (用于调试)
candump can0
```

## CAN 协议规范

### 帧格式

- **协议**: CAN 2.0B 扩展帧
- **ID 长度**: 29 位
- **波特率**: 1 Mbps
- **数据长度**: 0-8 字节

### CAN ID 结构

```
Bit 28-21: 命令类型 (8 bits)
Bit 20-14: 保留 (7 bits, 设为 0)
Bit 13-7:  目标设备 ID (7 bits, 1-127)
Bit 6-0:   源设备 ID (7 bits, 0=主控)
```

### 命令 ID

| 命令 | ID | 描述 |
|---------|-----|-------------|
| HAND_INFO | 0x50 | 查询手部信息 |
| HAND_CONTROL | 0x51 | 控制所有手指 |
| FINGER_CONTROL | 0x52 | 控制单个手指 |
| STATUS_QUERY | 0x53 | 查询状态 |
| PARAM_SET | 0x54 | 设置参数 |
| PARAM_GET | 0x55 | 获取参数 |
| FAULT_CLEAR | 0x56 | 清除故障 |
| EMERGENCY_STOP | 0x57 | 紧急停止 |
| DEVICE_ID_SET | 0x58 | 设置设备 ID |
| SAVE_CONFIG | 0x59 | 保存配置 |

### 响应 ID

响应使用命令 ID + 0x80:
- HAND_INFO (0x50) → 响应 ID 0xD0
- STATUS_QUERY (0x53) → 响应 ID 0xD3

## 参考

### 官方文档

1. **[因时机器人仿人五指灵巧手--RH56用户手册V1.09cn_.pdf](./docs/因时机器人仿人五指灵巧手--RH56用户手册V1.09cn_.pdf)**
   - 完整用户手册
   - 机械规格
   - 安装指南

2. **[因时机器人仿人五指灵巧手--CAN增补协议V0.0.2cn.pdf](./docs/因时机器人仿人五指灵巧手--CAN增补协议V0.0.2cn.pdf)**
   - CAN 协议规范
   - 消息格式
   - 命令参考

3. **[因时机器人仿人五指灵巧手使用说明V0.0.2cn.pdf](./docs/因时机器人仿人五指灵巧手使用说明V0.0.2cn.pdf)**
   - 操作说明
   - 安全指南
   - 维护程序

4. **[因时机器人仿人五指灵巧手--上位机操作说明V0.0.1cn.pdf](./docs/因时机器人仿人五指灵巧手--上位机操作说明V0.0.1cn.pdf)**
   - 主机软件操作
   - 配置工具

5. **[因时机器人仿人五指灵巧手--双自由度手腕用户手册V0.0.2cn.pdf](./docs/因时机器人仿人五指灵巧手--双自由度手腕用户手册V0.0.2cn.pdf)**
   - 手腕模块文档 (用于 RH56DFX-2R)

6. **[因时机器人灵巧手--触觉手用户手册V1.0.0cn.pdf](./docs/因时机器人灵巧手--触觉手用户手册V1.0.0cn.pdf)**
   - 触觉传感器版本 (RH56BFX)

### 外部链接

- [Inspire Robots Official](http://www.inspire-robots.com/)
- [python-can Documentation](https://python-can.readthedocs.io/)
- [MCP Protocol](https://modelcontextprotocol.io/)

## 架构

```
inspire_rh56_mcp_server.py
├── SDK_METADATA      — SDK 版本和源码信息
├── RH56CANBridge     — CAN 通信桥接
│   ├── _build_can_id()      — CAN ID 构造
│   ├── connect()            — CAN 接口设置
│   ├── set_finger_position() — 位置控制
│   ├── set_finger_force()    — 力控制
│   └── check_faults()       — 安全监控
└── MCP Tools         — FastMCP 工具定义
```

## 文件结构

```
rosclaw-inspire-rh56-mcp/
├── src/
│   ├── inspire_rh56_mcp_server.py   # MCP server (~400 行)
│   └── inspire_rh56_bridge.py       # CAN 桥接 (~350 行)
├── tests/
│   └── test_inspire_rh56_bridge.py  # 单元测试
├── config/
│   └── mcp_config.json              # MCP 客户端配置
├── pyproject.toml
├── README.md
└── LICENSE
```

## 依赖

- Python 3.10+
- `mcp[fastmcp]` — MCP server 框架
- `python-can` — CAN 总线通信
- `pyserial` — 用于串口-CAN 适配器

## 许可证

MIT License — See [LICENSE](LICENSE)

底层 RH56 硬件和协议是因时机器人专有的。

## Part of ROSClaw

- [rosclaw-g1-dds-mcp](https://github.com/ros-claw/rosclaw-g1-dds-mcp) — Unitree G1 人形机器人
- [rosclaw-ur-ros2-mcp](https://github.com/ros-claw/rosclaw-ur-ros2-mcp) — UR5 通过 ROS2
- [rosclaw-ur-rtde-mcp](https://github.com/ros-claw/rosclaw-ur-rtde-mcp) — UR 通过 RTDE
- [rosclaw-gimbal-mcp](https://github.com/ros-claw/rosclaw-gimbal-mcp) — GCU 云台
- [rosclaw-inspire-rh56-mcp](https://github.com/ros-claw/rosclaw-inspire-rh56-mcp) — Inspire RH56 手部 (本仓库)

---

**Generated by ROSClaw SDK-to-MCP Transformer**

*SDK Version: RH56 V1.09 | Protocol: CAN 2.0B | Baudrate: 1 Mbps*
