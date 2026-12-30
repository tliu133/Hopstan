#include "common.hpp"

using namespace hopstan;

TEST(Params, ReadsSectionsCommentsAndOverrides) {
  ParamFile f = ParamFile::parse("# x\n[a]\nb = 1.5  # note\n[c]\nb = -2e-3\n");
  EXPECT_DOUBLE_EQ(f.get("a.b"), 1.5);
  EXPECT_DOUBLE_EQ(f.get("c.b"), -2e-3);
  f.apply_override("a.b=3");
  EXPECT_DOUBLE_EQ(f.get("a.b"), 3.0);
}

TEST(Params, RejectsUnknownKeysAndBadLines) {
  ParamFile f = ParamFile::parse("[a]\nb = 1\n");
  EXPECT_ANY_THROW(f.get("a.c"));
  EXPECT_ANY_THROW(f.apply_override("a.c=1"));
  EXPECT_ANY_THROW(f.apply_override("a.b=abc"));
  EXPECT_ANY_THROW(ParamFile::parse("[a]\nb = hello\n"));
}

TEST(Params, NominalMassIsNineHundredGrams) { EXPECT_NEAR(nominal().mass, 0.9, 1e-9); }

TEST(Params, MotorTorqueFallsWithSpeed) {
  const MotorParams m = nominal().motor;
  EXPECT_NEAR(m.torque_limit_at(0.0), m.kt * m.current_limit, 1e-9);
  EXPECT_LT(m.torque_limit_at(110.0), m.torque_limit_at(60.0));
  EXPECT_GE(m.torque_limit_at(500.0), 0.0);
}
