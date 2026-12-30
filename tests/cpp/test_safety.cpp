#include <cmath>
#include <limits>

#include "common.hpp"
#include "hopstan/safety.hpp"

using namespace hopstan;

class SafetyTest : public ::testing::Test {
 protected:
  Params p = nominal();
  SafetyMonitor s{p};
  SensorFrame f;
  PolarLeg leg;
  double pitch = 0.0;
  void SetUp() override { leg.r = 0.17; }
  Trip run(int cycles) {
    for (int i = 0; i < cycles; ++i) s.check(f, leg, pitch, 0.001);
    return s.tripped();
  }
};

TEST_F(SafetyTest, QuietOperationDoesNotTrip) { EXPECT_EQ(run(10000), Trip::kNone); }

TEST_F(SafetyTest, SingleBadLegSampleIsIgnored) {
  run(1);
  leg.r = 0.05;
  EXPECT_EQ(run(2), Trip::kNone);
  leg.r = 0.17;
  run(1);
  leg.r = 0.05;
  EXPECT_EQ(run(3), Trip::kJointLimit);
}

TEST_F(SafetyTest, StartOnTheFoldedStopIsAllowedForAMoment) {
  leg.r = p.leg.r_min;
  EXPECT_EQ(run(900), Trip::kNone);
  EXPECT_EQ(run(200), Trip::kJointLimit);
}

TEST_F(SafetyTest, LostTelemetry) {
  f.motor[kKnee].missed = 5;
  EXPECT_EQ(run(1), Trip::kNone);
  f.motor[kKnee].missed = 6;
  EXPECT_EQ(run(1), Trip::kTelemetry);
}

TEST_F(SafetyTest, PitchAndNotANumber) {
  pitch = std::numeric_limits<double>::quiet_NaN();
  EXPECT_EQ(run(1), Trip::kPitch);
}

TEST_F(SafetyTest, DriveFault) {
  f.motor[kWheel].fault = 2;
  EXPECT_EQ(run(1), Trip::kDriveFault);
}

TEST_F(SafetyTest, ShortPeaksPassButHeatingTrips) {
  f.motor[kHip].current = 20.0;
  EXPECT_EQ(run(100), Trip::kNone);
  EXPECT_EQ(run(5000), Trip::kCurrent);
}

TEST_F(SafetyTest, FirstReasonIsLatchedAndTheLegIsDamped) {
  s.trip(Trip::kOperator);
  f.motor[kHip].fault = 1;
  EXPECT_EQ(run(5), Trip::kOperator);
  const CommandFrame c = s.damping_command();
  EXPECT_EQ(c[kKnee].mode, DriveMode::kImpedance);
  EXPECT_DOUBLE_EQ(c[kKnee].kp, 0.0);
  EXPECT_GT(c[kKnee].kd, 0.0);
  EXPECT_EQ(c[kWheel].mode, DriveMode::kOff);
}
