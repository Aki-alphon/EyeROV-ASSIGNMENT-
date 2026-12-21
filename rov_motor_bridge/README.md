# ROV Motor Control Firmware Simulator & ROS 2 Bridge

A ROS 2 (Jazzy) package (`rov_motor_bridge`) that subscribes to velocity commands (`/cmd_vel`), converts them into vectored 4-thruster RPM targets, simulates realistic motor dynamics, and streams RPM telemetry back to ROS 2 topics.

---

## Architecture

```text
  /cmd_vel (geometry_msgs/Twist)
        │
        ▼
┌───────────────────────────────────────────┐
│           MotorBridgeNode (50 Hz)         │
│  • Command timeout failsafe (0.5 s)       │
│  • Parameterized via motor_params.yaml    │
└───────────────────┬───────────────────────┘
                    │
                    ▼
┌───────────────────────────────────────────┐
│         MotorFirmwareSimulator            │
│  • 4-thruster vectored mixing (FL,FR,RL,RR)│
│  • Deadband & RPM saturation              │
│  • First-order lag + slew-rate limiting   │
└───────────────────┬───────────────────────┘
                    │
        ┌───────────┴───────────┐
        ▼                       ▼
  /motor_rpm             /motor_target_rpm
(Float64MultiArray)     (Float64MultiArray)
```

### Thruster Mixing Matrix
Thruster order: `[Front-Left, Front-Right, Rear-Left, Rear-Right]`

- **Front-Left**: `+surge - sway - yaw`
- **Front-Right**: `+surge + sway + yaw`
- **Rear-Left**: `+surge + sway - yaw`
- **Rear-Right**: `+surge - sway + yaw`

---

## Prerequisites

- **ROS 2 Jazzy** (`/opt/ros/jazzy`)
- `colcon` build tool
- C++17 compiler (`g++`)

---

## Build & Test

```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-select rov_motor_bridge --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3
```

Run unit tests (GoogleTest):
```bash
colcon test --packages-select rov_motor_bridge
colcon test-result --verbose
```

---

## Usage

### 1. Launch the Bridge Node
```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch rov_motor_bridge motor_bridge.launch.py
```

### 2. Monitor Telemetry
```bash
ros2 topic echo /motor_rpm
```

### 3. Send Velocity Commands
```bash
# Forward surge
ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 1.0, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.0}}"

# Pure yaw
ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.0, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 1.0}}"
```

---

## Configuration

Parameters are defined in `config/motor_params.yaml`:

| Parameter | Default | Description |
| :--- | :--- | :--- |
| `max_rpm` | `3000.0` | Maximum absolute RPM per thruster |
| `min_rpm_deadband` | `25.0` | Deadband threshold below which RPM is zeroed |
| `time_constant_sec` | `0.15` | First-order motor response time constant (s) |
| `max_rpm_per_sec` | `6000.0` | Maximum acceleration/deceleration slew rate (RPM/s) |
| `linear_gain` | `1000.0` | Surge velocity (`m/s`) to RPM gain |
| `lateral_gain` | `1000.0` | Sway velocity (`m/s`) to RPM gain |
| `angular_gain` | `500.0` | Yaw rate (`rad/s`) to RPM gain |
| `publish_rate_hz` | `50.0` | Simulation and telemetry publish rate (Hz) |
| `cmd_timeout_sec` | `0.5` | Failsafe timeout to zero RPMs if `/cmd_vel` stops |
