#include "rov_motor_bridge/motor_firmware_simulator.hpp"

#include <algorithm>
#include <cmath>

namespace rov_motor_bridge
{

MotorFirmwareSimulator::MotorFirmwareSimulator(const MotorSimConfig & config)
: config_(config)
{
}

double MotorFirmwareSimulator::applyDeadbandAndClamp(double rpm) const
{
  if (std::abs(rpm) < config_.min_rpm_deadband) {
    return 0.0;
  }
  return std::clamp(rpm, -config_.max_rpm, config_.max_rpm);
}

void MotorFirmwareSimulator::setVelocityCommand(double linear_x, double linear_y, double angular_z)
{
  const double surge = linear_x * config_.linear_gain;
  const double sway = linear_y * config_.lateral_gain;
  const double yaw = angular_z * config_.angular_gain;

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
  if (dt_sec <= 0.0) {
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
