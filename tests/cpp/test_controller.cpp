#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>

#include "common.hpp"
#include "hopstan/controller.hpp"
#include "hopstan/logger.hpp"

using namespace hopstan;

namespace {
SensorFrame standing(const Params& p, double t, double r) {
  const Leg leg(p);
  const Vec2 qm = leg.motor_from_joint(leg.inverse(r, 0.0));
  SensorFrame f;
  f.t = t;
  f.motor[kHip].pos = qm[0];
  f.motor[kKnee].pos = qm[1];
  f.imu.az = kGravity;
  return f;
}
}  // namespace

TEST(Controller, HoldMovesSmoothlyToTheTouchdownPose) {
  const Params p = nominal();
  Controller c(p, WheelMode::kActive);
  c.start(0.23, 0.05);
  const SensorFrame f0 = standing(p, 0.0, 0.10);
  CommandFrame cmd = c.update(f0);
  EXPECT_EQ(cmd[kHip].mode, DriveMode::kImpedance);
  EXPECT_NEAR(cmd[kKnee].pos, f0.motor[kKnee].pos, 1e-6);
  for (int k = 1; k <= 600; ++k) cmd = c.update(standing(p, 0.001 * k, 0.10));
  const Leg leg(p);
  EXPECT_NEAR(cmd[kKnee].pos, leg.motor_from_joint(leg.inverse(p.leg.r_touchdown, 0.0))[1], 1e-6);
}

TEST(Controller, StandCarriesTheWeight) {
  const Params p = nominal();
  Controller c(p, WheelMode::kActive);
  c.start(p.leg.r_touchdown + p.leg.foot_radius, 0.05);
  c.update(standing(p, 0.0, p.leg.r_touchdown));
  c.set_behavior(Behavior::kStand);
  const CommandFrame cmd = c.update(standing(p, 0.001, p.leg.r_touchdown));
  const Leg leg(p);
  const Vec2 q = leg.inverse(p.leg.r_touchdown, 0.0);
  const Vec2 tau = leg.joint_torque_from_motor(Vec2(cmd[kHip].torque, cmd[kKnee].torque));
  EXPECT_NEAR(leg.axial_force(q, tau), p.supported_mass() * kGravity, 0.05);
}

TEST(Controller, StopDampsTheLeg) {
  const Params p = nominal();
  Controller c(p, WheelMode::kActive);
  c.start(0.23, 0.05);
  c.update(standing(p, 0.0, 0.17));
  c.stop();
  const CommandFrame cmd = c.update(standing(p, 0.001, 0.17));
  EXPECT_EQ(c.status().trip, Trip::kOperator);
  EXPECT_DOUBLE_EQ(cmd[kHip].kp, 0.0);
}

TEST(Logger, WritesEveryRowWithAllColumns) {
  const std::string path = ::testing::TempDir() + "hopstan_log.csv";
  {
    Logger log(path, {"source: simulation"}, 16);
    for (int i = 0; i < 1000; ++i) {
      LogRow row;
      row.sensors.t = i;
      log.push(row, true);
    }
    EXPECT_EQ(log.dropped(), 0U);
  }
  std::ifstream f(path);
  std::string line, header;
  std::getline(f, line);
  EXPECT_EQ(line, "# source: simulation");
  std::getline(f, header);
  int rows = 0;
  while (std::getline(f, line)) {
    ASSERT_EQ(std::count(line.begin(), line.end(), ','), std::count(header.begin(), header.end(), ','));
    ++rows;
  }
  EXPECT_EQ(rows, 1000);
  std::remove(path.c_str());
}
