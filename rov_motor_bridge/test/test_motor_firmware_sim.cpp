#include <gtest/gtest.h>
#include "rov_motor_bridge/motor_firmware_simulator.hpp"

using rov_motor_bridge::MotorFirmwareSimulator;
using rov_motor_bridge::MotorSimConfig;

TEST(MotorFirmwareSimulatorTest, SurgeCommandMixesEqually)
{
  MotorFirmwareSimulator sim;
  sim.setVelocityCommand(1.0, 0.0, 0.0);

  const auto & targets = sim.targetRpms();
  for (double rpm : targets) {
    EXPECT_DOUBLE_EQ(rpm, 1000.0);
  }
}

TEST(MotorFirmwareSimulatorTest, YawCommandMixesDifferentially)
{
  MotorFirmwareSimulator sim;
  sim.setVelocityCommand(0.0, 0.0, 1.0);

  const auto & targets = sim.targetRpms();
  EXPECT_DOUBLE_EQ(targets[0], -500.0);  // FL
  EXPECT_DOUBLE_EQ(targets[1], 500.0);   // FR
  EXPECT_DOUBLE_EQ(targets[2], -500.0);  // RL
  EXPECT_DOUBLE_EQ(targets[3], 500.0);   // RR
}

TEST(MotorFirmwareSimulatorTest, SaturationAndDeadband)
{
  MotorSimConfig cfg;
  cfg.max_rpm = 2000.0;
  cfg.min_rpm_deadband = 50.0;
  MotorFirmwareSimulator sim(cfg);

  // Above max_rpm -> clamped
  sim.setVelocityCommand(5.0, 0.0, 0.0);
  EXPECT_DOUBLE_EQ(sim.targetRpms()[0], 2000.0);

  // Below deadband -> zero
  sim.setVelocityCommand(0.01, 0.0, 0.0);
  EXPECT_DOUBLE_EQ(sim.targetRpms()[0], 0.0);
}

TEST(MotorFirmwareSimulatorTest, FirstOrderResponseConvergesToTarget)
{
  MotorSimConfig cfg;
  cfg.time_constant_sec = 0.1;
  cfg.max_rpm_per_sec = 20000.0;
  MotorFirmwareSimulator sim(cfg);

  sim.setVelocityCommand(1.0, 0.0, 0.0);  // Target = 1000 RPM
  for (int i = 0; i < 100; ++i) {
    sim.step(0.02);
  }

  EXPECT_NEAR(sim.actualRpms()[0], 1000.0, 1.0);
}

TEST(MotorFirmwareSimulatorTest, SlewRateLimiting)
{
  MotorSimConfig cfg;
  cfg.time_constant_sec = 0.0;  // Instantaneous lag, only slew rate active
  cfg.max_rpm_per_sec = 1000.0;
  MotorFirmwareSimulator sim(cfg);

  sim.setVelocityCommand(2.0, 0.0, 0.0);  // Target = 2000 RPM
  sim.step(0.1);                          // Max delta = 100 RPM

  EXPECT_DOUBLE_EQ(sim.actualRpms()[0], 100.0);
}
