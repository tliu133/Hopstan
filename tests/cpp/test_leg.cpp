#include <cmath>

#include "common.hpp"
#include "hopstan/leg.hpp"

using namespace hopstan;

class LegTest : public ::testing::Test {
 protected:
  Params p = nominal();
  Leg leg{p};
};

TEST_F(LegTest, InverseUndoesForward) {
  for (double r = 0.075; r < 0.189; r += 0.01) {
    for (double angle = -0.8; angle <= 0.8; angle += 0.2) {
      const PolarLeg out = leg.polar(leg.inverse(r, angle), Vec2::Zero());
      EXPECT_NEAR(out.r, r, 1e-9);
      EXPECT_NEAR(out.angle, angle, 1e-9);
    }
  }
}

TEST_F(LegTest, FootIsBelowTheHipAndInFrontForPositiveAngles) {
  const Vec2 foot = leg.foot_position(leg.inverse(0.17, 0.3));
  EXPECT_GT(foot[0], 0.0);
  EXPECT_LT(foot[1], 0.0);
}

TEST_F(LegTest, JacobianMatchesFiniteDifferences) {
  const Vec2 q = leg.inverse(0.15, 0.2);
  const double h = 1e-6;
  for (int i = 0; i < 2; ++i) {
    Vec2 d = Vec2::Zero();
    d[i] = h;
    const Vec2 numeric = (leg.foot_position(q + d) - leg.foot_position(q - d)) / (2 * h);
    EXPECT_LT((leg.jacobian(q).col(i) - numeric).norm(), 1e-8);
  }
}

TEST_F(LegTest, InverseVelocityMatchesPolarRates) {
  const Vec2 q = leg.inverse(0.14, -0.1);
  const PolarLeg out = leg.polar(q, leg.inverse_velocity(q, 0.7, -3.0));
  EXPECT_NEAR(out.r_dot, 0.7, 1e-9);
  EXPECT_NEAR(out.angle_dot, -3.0, 1e-9);
}

TEST_F(LegTest, JointTorqueDoesTheVirtualWork) {
  const Vec2 q = leg.inverse(0.13, 0.15);
  const double force = 60.0, torque = 0.5;
  const Vec2 tau = leg.joint_torque(q, force, torque);
  const double r_dot = 0.4, angle_dot = 1.7;
  EXPECT_NEAR(tau.dot(leg.inverse_velocity(q, r_dot, angle_dot)), force * r_dot + torque * angle_dot, 1e-9);
  EXPECT_NEAR(leg.axial_force(q, tau), force, 1e-9);
}

TEST_F(LegTest, MotorMapsAreConsistentAndConservePower) {
  const Vec2 q(-0.6, 1.3), dq(2.0, -5.0), tau(0.4, -3.0);
  EXPECT_LT((leg.joint_from_motor(leg.motor_from_joint(q)) - q).norm(), 1e-12);
  EXPECT_LT((leg.joint_torque_from_motor(leg.motor_torque(tau)) - tau).norm(), 1e-12);
  EXPECT_NEAR(leg.motor_torque(tau).dot(leg.motor_from_joint(dq)), tau.dot(dq), 1e-12);
}

TEST_F(LegTest, HipMotionAloneTurnsTheKneeMotor) {
  const Vec2 qm = leg.motor_from_joint(Vec2(0.3, 0.0));
  EXPECT_NEAR(qm[1], p.capstan.cable_sign * 0.3, 1e-12);
  EXPECT_NEAR(leg.motor_from_joint(Vec2(0.0, 0.5))[1], 1.5, 1e-12);
}
