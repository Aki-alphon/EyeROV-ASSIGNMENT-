#ifndef ROV_MOTOR_BRIDGE__MOTOR_FIRMWARE_SIMULATOR_HPP_
#define ROV_MOTOR_BRIDGE__MOTOR_FIRMWARE_SIMULATOR_HPP_

#include <array>
#include <cstddef>

namespace rov_motor_bridge
{

/// Configuration parameters for the 4-thruster ROV motor firmware simulator.
struct MotorSimConfig
{
  double max_rpm = 3000.0;           ///< Maximum absolute RPM per thruster.
  double min_rpm_deadband = 25.0;    ///< Deadband below which motor holds 0 RPM.
  double time_constant_sec = 0.15;   ///< First-order motor response time constant (s).
  double max_rpm_per_sec = 6000.0;   ///< Maximum acceleration/deceleration slew rate (RPM/s).
  double linear_gain = 1000.0;       ///< Conversion gain from linear velocity (m/s) to RPM.
  double lateral_gain = 1000.0;      ///< Conversion gain from lateral velocity (m/s) to RPM.
  double angular_gain = 500.0;       ///< Conversion gain from angular velocity (rad/s) to RPM.

  /// Return a sanitized copy with non-negative bounds enforced.
  MotorSimConfig sanitized() const;
};

/// Simulates motor control firmware: cmd_vel mixing, saturation, slew-rate limiting,
/// and first-order motor dynamics for a 4-thruster vectored underwater ROV.
/// Thruster order: [0: Front-Left, 1: Front-Right, 2: Rear-Left, 3: Rear-Right].
class MotorFirmwareSimulator
{
public:
  static constexpr std::size_t kNumMotors = 4;

  explicit MotorFirmwareSimulator(const MotorSimConfig & config = MotorSimConfig{});

  /// Compute target RPMs from velocity commands (surge, sway, yaw) and apply saturation/deadband.
  void setVelocityCommand(double linear_x, double linear_y, double angular_z);

  /// Advance the motor physics simulation by dt seconds.
  void step(double dt_sec);

  /// Reset all target and actual motor RPMs to zero.
  void reset();

  /// Get the current simulated motor RPMs.
  const std::array<double, kNumMotors> & actualRpms() const { return actual_rpms_; }

  /// Get the current target motor RPMs.
  const std::array<double, kNumMotors> & targetRpms() const { return target_rpms_; }

  /// Update simulator configuration.
  void setConfig(const MotorSimConfig & config) { config_ = config.sanitized(); }
  const MotorSimConfig & config() const { return config_; }

private:
  double applyDeadbandAndClamp(double rpm) const;

  MotorSimConfig config_;
  std::array<double, kNumMotors> target_rpms_{0.0, 0.0, 0.0, 0.0};
  std::array<double, kNumMotors> actual_rpms_{0.0, 0.0, 0.0, 0.0};
};

}  // namespace rov_motor_bridge

#endif  // ROV_MOTOR_BRIDGE__MOTOR_FIRMWARE_SIMULATOR_HPP_
