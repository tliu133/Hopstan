#include "common.hpp"
#include "hopstan/state_machine.hpp"

using namespace hopstan;

class MachineTest : public ::testing::Test {
 protected:
  Params p = nominal();
  HopStateMachine m{p};
  PhaseInput in;
  void SetUp() override {
    m.reset(0.0);
    in.r = in.r_command = p.leg.r_touchdown;
  }
  PhaseEvents at(double t) {
    in.t = t;
    return m.update(in);
  }
};

TEST_F(MachineTest, FullCycleCountsOneHop) {
  in.vz = -1.0;
  EXPECT_FALSE(at(0.10).touchdown);
  in.r -= 0.006;
  EXPECT_TRUE(at(0.11).touchdown);
  in.r_dot = -1.0;
  EXPECT_FALSE(at(0.14).bottom);
  in.r_dot = 0.01;
  EXPECT_TRUE(at(0.17).bottom);
  in.r = p.leg.r_touchdown + 0.001;
  EXPECT_TRUE(at(0.23).liftoff);
  EXPECT_EQ(m.hops(), 1);
  EXPECT_NEAR(m.last_stance_time(), 0.12, 1e-12);
}

TEST_F(MachineTest, ForceAloneDetectsTouchdown) {
  in.vz = -1.0;
  in.axial_force = p.hopper.touchdown_force + 1.0;
  EXPECT_TRUE(at(0.2).touchdown);
}

TEST_F(MachineTest, NoTouchdownWhileRisingOrRightAfterLiftoff) {
  in.r -= 0.02;
  in.vz = 0.5;
  EXPECT_FALSE(at(0.2).touchdown);
  in.vz = -0.5;
  m.reset(0.2);
  EXPECT_FALSE(at(0.21).touchdown);
}

TEST_F(MachineTest, StanceEndsAfterTheTimeLimit) {
  in.vz = -1.0;
  in.r -= 0.02;
  at(0.1);
  in.r_dot = 0.01;
  at(0.15);
  ASSERT_EQ(m.phase(), Phase::kExtension);
  EXPECT_FALSE(at(0.3).liftoff);
  EXPECT_TRUE(at(0.1 + p.hopper.max_stance_time + 0.01).liftoff);
}
