#include "rov_motor_bridge/motor_firmware_simulator.hpp"

#include <algorithm>
#include <cmath>

namespace rov_motor_bridge
{

MotorSimConfig MotorSimConfig::sanitized() const
{
  MotorSimConfig clean = *this;
  clean.max_rpm = std::isfinite(clean.max_rpm) ? std::max(0.0, clean.max_rpm) : 0.0;
  clean.min_rpm_deadband =
    std::isfinite(clean.min_rpm_deadband) ? std::max(0.0, clean.min_rpm_deadband) : 0.0;
  clean.time_constant_sec =
    std::isfinite(clean.time_constant_sec) ? std::max(0.0, clean.time_constant_sec) : 0.0;
  clean.max_rpm_per_sec =
    std::isfinite(clean.max_rpm_per_sec) ? std::max(0.0, clean.max_rpm_per_sec) : 0.0;
  clean.linear_gain = std::isfinite(clean.linear_gain) ? clean.linear_gain : 0.0;
  clean.lateral_gain = std::isfinite(clean.lateral_gain) ? clean.lateral_gain : 0.0;
  clean.angular_gain = std::isfinite(clean.angular_gain) ? clean.angular_gain : 0.0;
  return clean;
}

MotorFirmwareSimulator::MotorFirmwareSimulator(const MotorSimConfig & config)
: config_(config.sanitized())
{
}

double MotorFirmwareSimulator::applyDeadbandAndClamp(double rpm) const
{
  if (!std::isfinite(rpm) || std::abs(rpm) < config_.min_rpm_deadband) {
    return 0.0;
  }
  return std::clamp(rpm, -config_.max_rpm, config_.max_rpm);
}

void MotorFirmwareSimulator::setVelocityCommand(double linear_x, double linear_y, double angular_z)
{
  const double safe_vx = std::isfinite(linear_x) ? linear_x : 0.0;
  const double safe_vy = std::isfinite(linear_y) ? linear_y : 0.0;
  const double safe_wz = std::isfinite(angular_z) ? angular_z : 0.0;

  const double surge = safe_vx * config_.linear_gain;
  const double sway = safe_vy * config_.lateral_gain;
  const double yaw = safe_wz * config_.angular_gain;

  // Vectored 4-thruster ROV mixing:
  // FL: +surge - sway - yaw
  // FR: +surge + sway + yaw
  // RL: +surge + sway - yaw
  // RR: +surge - sway + yaw
  target_rpms_[0] = applyDeadbandAndClamp(surge - sway - yaw);
  target_rpms_[1] = applyDeadbandAndClamp(surge + sway + yaw);
  target_rpms_[2] = applyDeadbandAndClamp(surge + sway - yaw);
  target_rpms_[3] = applyDeadbandAndClamp(surge - sway + yaw);
}

void MotorFirmwareSimulator::step(double dt_sec)
{
  if (!std::isfinite(dt_sec) || dt_sec <= 0.0) {
    return;
  }

  const double max_delta = config_.max_rpm_per_sec * dt_sec;

  for (std::size_t i = 0; i < kNumMotors; ++i) {
    double desired = target_rpms_[i];
    double current = actual_rpms_[i];

    // First-order lag response: alpha = dt / (tau + dt)
    double next_rpm = desired;
    if (config_.time_constant_sec > 0.0) {
      const double alpha = dt_sec / (config_.time_constant_sec + dt_sec);
      next_rpm = current + alpha * (desired - current);
    }

    // Slew-rate limit
    const double delta = std::clamp(next_rpm - current, -max_delta, max_delta);
    actual_rpms_[i] = std::clamp(current + delta, -config_.max_rpm, config_.max_rpm);
  }
}

void MotorFirmwareSimulator::reset()
{
  target_rpms_.fill(0.0);
  actual_rpms_.fill(0.0);
}

}  // namespace rov_motor_bridge
