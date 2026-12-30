#include <cmath>

#include "common.hpp"
#include "hopstan/raibert.hpp"

using namespace hopstan;

TEST(Height, LowHopRaisesTheThrust) {
  const Params p = nominal();
  HeightController c(p);
  c.on_apex(0.10, 0.10);
  const double before = c.thrust(0.05, 0.10);
  c.on_apex(0.08, 0.10);
  EXPECT_GT(c.thrust(0.05, 0.10), before);
}

TEST(Height, ConvergesOnABouncerWithUnknownLoss) {
  const Params p = nominal();
  HeightController c(p);
  const double weight = p.supported_mass() * kGravity;
  double h = 0.05;
  for (int i = 0; i < 40; ++i) {
    c.on_apex(h, 0.15);
    const double stroke = 0.05;
    h += (c.thrust(stroke, 0.15) * stroke - 0.55) / weight;  // 0.55 J lost per hop
  }
  EXPECT_NEAR(h, 0.15, 0.001);
}

TEST(Height, ThrustIsLimited) {
  const Params p = nominal();
  HeightController c(p);
  for (int i = 0; i < 50; ++i) c.on_apex(0.0, 0.5);
  EXPECT_LE(c.thrust(0.05, 0.5), p.hopper.thrust_max);
}

TEST(Stance, NoPullingAndHipStaysInsideTheFrictionCone) {
  const Params p = nominal();
  StanceController c(p);
  const Leg leg(p);
  PolarLeg s;
  s.r = 0.14;
  BaseState b;
  b.pitch = 0.7;
  const StanceOutput out = c.compute(leg.inverse(0.14, 0.0), s, b, 0.0, 0.0, 0.0);
  EXPECT_GT(out.axial_force, 0.0);
  EXPECT_LE(std::abs(out.leg_torque) / s.r, p.friction * out.axial_force);
  EXPECT_GT(out.leg_torque, 0.0);  // nose up: the leg is pushed forward, the body down
  s.r = 0.185;
  EXPECT_DOUBLE_EQ(c.compute(leg.inverse(0.185, 0.0), s, b, 0.0, 0.0, 0.0).axial_force, 0.0);
}

TEST(Swing, FootGoesInFrontWhenMovingForward) {
  SwingPlanner s(nominal());
  EXPECT_GT(s.touchdown_angle(0.5, 0.5, 0.1), 0.0);
  EXPECT_NEAR(s.touchdown_angle(0.0, 0.0, 0.1), 0.0, 1e-12);
  // Too fast: foot further in front, which brakes.
  EXPECT_GT(s.touchdown_angle(0.5, 0.2, 0.1), s.touchdown_angle(0.5, 0.5, 0.1));
}

TEST(Swing, ReferenceStartsAtTheLegAndEndsAtTouchdownPose) {
  const Params p = nominal();
  SwingPlanner s(p);
  PolarLeg start;
  start.r = 0.171;
  start.angle = -0.2;
  BaseState b;
  b.z = p.leg.r_touchdown + p.leg.foot_radius;
  b.vz = 1.5;
  s.start(1.0, start, b);
  EXPECT_NEAR(s.flight_time(), 2 * 1.5 / kGravity, 1e-6);
  EXPECT_NEAR(s.reference(1.0, b, 0.1).r, 0.171, 1e-12);
  EXPECT_NEAR(s.reference(1.0, b, 0.1).angle, -0.2, 1e-12);
  EXPECT_NEAR(s.reference(1.0 + 0.38 * s.flight_time(), b, 0.1).r, p.hopper.r_retract, 1e-9);
  b.pitch = 0.05;
  const PolarLeg end = s.reference(1.0 + 0.95 * s.flight_time(), b, 0.1);
  EXPECT_NEAR(end.r, p.leg.r_touchdown, 1e-9);
  EXPECT_NEAR(end.angle, 0.1 - 0.05, 1e-9);  // world angle, body turned away
}
