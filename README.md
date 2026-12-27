# ros2_can_joint_ctrl

> Real-time **ROS 2 Jazzy (Modern C++17)** & **Linux SocketCAN** robotic joint servo controller with a **CiA 402** state machine, **heartbeat watchdog E-Stop**, and **ARM64 (Raspberry Pi 5)** latency/jitter benchmark.

## System Architecture

```mermaid
flowchart LR
    B["trajectory_bench_node<br/>200 Hz Sine/Step + Benchmark"] -- "/joint_cmd (SensorDataQoS)" --> C["can_bridge_node<br/>Dedicated RX Thread + Watchdog"]
    C -- "/joint_state (SensorDataQoS)" --> B
    C -- "/joint_fault (Reliable QoS)" --> B
    C <-- "SocketCAN (vcan0 / can0)<br/>RPDO 0x201 / TPDO 0x181<br/>Heartbeat 0x701 / E-Stop 0x080" --> S["joint_sim_node<br/>500 Hz CiA 402 FSM + Servo Plant"]
```

## Key Engineering Highlights

- **Zero-UB Big-Endian CAN Protocol (`can_protocol.hpp`)**: CANopen-inspired 11-bit standard CAN frames (`RPDO 0x200+id`, `TPDO 0x180+id`, `Heartbeat 0x700+id`, `E-Stop 0x080`) using explicit fixed-point scaling and manual byte-shift packing/unpacking (portable and alignment-safe on ARM64 / x86_64).
- **Industrial CiA 402 Safety FSM (`cia402_fsm.hpp`)**: Full enable sequence (`SWITCH_ON_DISABLED` -> `READY_TO_SWITCH_ON` -> `SWITCHED_ON` -> `OPERATION_ENABLED`) with fault latching and **rising-edge `FAULT_RESET`** protection.
- **Linux SocketCAN RAII Wrapper (`socketcan_iface.hpp`)**: Uses kernel-level `CAN_RAW_FILTER` to minimize userspace wakeups and non-blocking `poll()` inside a dedicated RX thread decoupled from the ROS 2 executor.
- **QoS Split & Heartbeat Watchdog (`can_bridge_node.cpp`)**: High-frequency telemetry runs on `SensorDataQoS` (`BestEffort`, `KeepLast(1)`), while safety/fault alerts run on `Reliable` QoS. Missing heartbeat beyond `heartbeat_timeout_ms` automatically broadcasts CAN E-Stop (`0x080`).
- **Deterministic Fixed-Step Plant & Benchmark (`joint_sim_node.cpp`, `trajectory_bench_node.cpp`)**: 500 Hz cascaded Position-P / Velocity-PI dynamics using `clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME)` plus automated jitter, latency, tracking RMSE, and watchdog reaction benchmarking.

## Quick Start (Ubuntu 24.04 + ROS 2 Jazzy)

```bash
# 1. Bring up virtual CAN interface (swap vcan0 -> can0 for real hardware)
sudo modprobe vcan
sudo ip link add dev vcan0 type vcan 2>/dev/null || true
sudo ip link set up vcan0

# 2. Clone & build
mkdir -p ~/ros2_ws/src
git clone https://github.com/alamb12/ros2_can_joint_ctrl.git ~/ros2_ws/src/ros2_can_joint_ctrl
cd ~/ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --packages-select ros2_can_joint_ctrl
source install/setup.bash

# 3. Run unit test
./build/ros2_can_joint_ctrl/test_core

# 4. Launch full closed-loop + automated watchdog benchmark
ros2 launch ros2_can_joint_ctrl joint_system.launch.py
```

### Live CAN Bus Inspection (Optional 2nd Terminal)

```bash
candump -tz vcan0
```

## Raspberry Pi 5 (ARM64) Benchmark Results

*Measured on Raspberry Pi 5 (8 GB, Ubuntu 24.04.5 LTS, Linux 6.8.0-raspi, ROS 2 Jazzy) — pending live run update.*
