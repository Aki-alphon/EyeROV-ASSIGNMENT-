# Robotics & Firmware Intern — Problem Statement Submission

**Package:** `rov_motor_bridge` (ROS 2 Jazzy / C++17)  
**Objective:** Build a motor control firmware simulator and ROS 2 communication bridge that subscribes to velocity commands (`/cmd_vel`), converts them into corresponding thruster RPMs, simulates realistic motor response behavior, and streams RPM telemetry back to ROS 2 topics.

---

## 1. System Architecture

The package decouples **hardware-independent firmware logic** from the **ROS 2 middleware** so the simulator can be unit-tested in isolation and easily swapped with real ESC/CAN/UART drivers.

```text
  /cmd_vel (geometry_msgs/msg/Twist)
        │
        ▼
┌────────────────────────────────────────────────────────┐
│               MotorBridgeNode (50 Hz)                  │
│  • Subscribes to /cmd_vel                              │
│  • Enforces command-timeout failsafe (0.5 s -> 0 RPM)  │
│  • Loads runtime parameters from motor_params.yaml     │
└───────────────────────────┬────────────────────────────┘
                            │
                            ▼
┌────────────────────────────────────────────────────────┐
│             MotorFirmwareSimulator (C++)               │
│  • 4-thruster vectored mixing (FL, FR, RL, RR)         │
│  • Deadband & RPM saturation                           │
│  • First-order lag + slew-rate acceleration limiting   │
└───────────────────────────┬────────────────────────────┘
                            │
            ┌───────────────┴───────────────┐
            ▼                               ▼
      /motor_rpm                    /motor_target_rpm
  (Float64MultiArray)              (Float64MultiArray)
```

---

## 2. Firmware Model & Thruster Mixing

### Vectored 4-Thruster Mixing
Thruster array order: `[Front-Left, Front-Right, Rear-Left, Rear-Right]`

Given body-frame velocity commands `(linear.x, linear.y, angular.z)`:
- `surge = linear.x * linear_gain`
- `sway  = linear.y * lateral_gain`
- `yaw   = angular.z * angular_gain`

Target RPMs are computed as:
- **Front-Left:**  `+surge - sway - yaw`
- **Front-Right:** `+surge + sway + yaw`
- **Rear-Left:**   `+surge + sway - yaw`
- **Rear-Right:**  `+surge - sway + yaw`

### Motor Response Dynamics
1. **Deadband & Saturation:** Commands below `min_rpm_deadband` are zeroed; commands above `max_rpm` are clamped.
2. **First-Order Lag:** Models electrical/mechanical inertia:
   $$\omega_{\text{next}} = \omega_{\text{curr}} + \frac{\Delta t}{\tau + \Delta t}(\omega_{\text{target}} - \omega_{\text{curr}})$$
3. **Slew-Rate Limiting:** Caps acceleration/deceleration to `max_rpm_per_sec * dt`.
4. **Failsafe Timeout:** If no `/cmd_vel` message is received within `cmd_timeout_sec`, target RPMs automatically decay to `0.0`.

---

## 3. ROS 2 Interface

### Topics
| Topic | Direction | Message Type | Description |
| :--- | :--- | :--- | :--- |
| `/cmd_vel` | Subscribed | `geometry_msgs/msg/Twist` | Input surge, sway, and yaw velocity commands |
| `/motor_rpm` | Published | `std_msgs/msg/Float64MultiArray` | Simulated actual thruster RPMs `[FL, FR, RL, RR]` |
| `/motor_target_rpm` | Published | `std_msgs/msg/Float64MultiArray` | Target thruster RPMs after mixing & clamping |

### Parameters (`config/motor_params.yaml`)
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

---

## 4. Build, Test & Run

### Prerequisites
- **ROS 2 Jazzy** (`/opt/ros/jazzy`)
- `colcon`, `cmake`, `g++` (C++17)

### Build
```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-select rov_motor_bridge --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3
```

### Run Unit Tests
```bash
colcon test --packages-select rov_motor_bridge
colcon test-result --verbose
```
*All 7 GoogleTest cases cover surge mixing, yaw mixing, saturation, deadband, first-order convergence, slew-rate limiting, non-finite (`NaN`/`Inf`) input handling, and config sanitization.*

### Launch & Verify Live Telemetry
**Terminal 1 — Start the bridge node:**
```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch rov_motor_bridge motor_bridge.launch.py
```

**Terminal 2 — Monitor RPM telemetry:**
```bash
source /opt/ros/jazzy/setup.bash
ros2 topic echo /motor_rpm
```

**Terminal 3 — Publish velocity commands:**
```bash
source /opt/ros/jazzy/setup.bash
# Forward surge
ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 1.0, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.0}}"
```

---

## 5. Project Structure

```text
rov_motor_bridge/
├── CMakeLists.txt
├── package.xml
├── README.md
├── config/
│   └── motor_params.yaml
├── include/rov_motor_bridge/
│   └── motor_firmware_simulator.hpp
├── launch/
│   └── motor_bridge.launch.py
├── src/
│   ├── motor_bridge_node.cpp
│   └── motor_firmware_simulator.cpp
└── test/
    └── test_motor_firmware_sim.cpp
```
