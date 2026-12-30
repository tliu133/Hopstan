#include "common.hpp"
#include "hopstan/reaction_wheel.hpp"

using namespace hopstan;

TEST(Wheel, PushesTheBodyBackAndRespectsTheTorqueLimit) {
  const Params p = nominal();
  ReactionWheel w(p, WheelMode::kActive);
  BaseState b;
  b.pitch = 0.01;
  const MotorCommand c = w.flight(b, 0.0, 0.0, {});
  EXPECT_LT(w.body_torque(), 0.0);
  EXPECT_DOUBLE_EQ(c.torque, -w.body_torque());
  b.pitch = 1.0;
  EXPECT_DOUBLE_EQ(w.flight(b, 0.0, 0.0, {}).torque, p.reaction.torque_limit);
}

TEST(Wheel, CancelsTheHipReaction) {
  ReactionWheel w(nominal(), WheelMode::kActive);
  w.flight({}, 0.0, 0.03, {});
  EXPECT_NEAR(w.body_torque(), -0.03, 1e-12);
}

TEST(Wheel, OnlyBrakesAtTheSpeedLimit) {
  const Params p = nominal();
  ReactionWheel w(p, WheelMode::kActive);
  BaseState b;
  b.pitch = 0.2;
  MotorState m;
  m.vel = p.reaction.speed_limit + 1.0;
  EXPECT_DOUBLE_EQ(w.flight(b, 0.0, 0.0, m).torque, 0.0);
  b.pitch = -0.2;
  EXPECT_LT(w.flight(b, 0.0, 0.0, m).torque, 0.0);
}

TEST(Wheel, StanceSlowsTheWheelDown) {
  ReactionWheel w(nominal(), WheelMode::kActive);
  MotorState m;
  m.vel = 80.0;
  EXPECT_LT(w.stance(m).torque, 0.0);
  m.vel = -80.0;
  EXPECT_GT(w.stance(m).torque, 0.0);
}

TEST(Wheel, LockedModeHoldsThePosition) {
  ReactionWheel w(nominal(), WheelMode::kLocked);
  MotorState m;
  m.pos = 0.7;
  BaseState b;
  b.pitch = 0.3;
  EXPECT_EQ(w.flight(b, 0.0, 0.1, m).mode, DriveMode::kImpedance);
  m.pos = 0.9;
  EXPECT_DOUBLE_EQ(w.stance(m).pos, 0.7);
}
