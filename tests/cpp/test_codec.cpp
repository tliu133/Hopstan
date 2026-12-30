#include "common.hpp"
#include "hopstan/codec.hpp"

extern "C" {
#include "protocol.h"
}

using namespace hopstan;

TEST(Codec, CommandSurvivesTheDriversDecoder) {
  const CanFrame f = codec::command(2, codec::NodeMode::kImpedance, true, false, 9, -12.34567, 0.4321);
  EXPECT_EQ(f.id, 0x082U);
  actuator_dbc_command_t m{};
  ASSERT_EQ(actuator_dbc_command_unpack(&m, f.data, f.len), 0);
  EXPECT_EQ(m.mode, MODE_IMPEDANCE);
  EXPECT_EQ(m.enable, 1);
  EXPECT_NEAR(m.position_target * 1e-5, -12.34567, 1e-5);
  EXPECT_NEAR(m.torque_target * 1e-4, 0.4321, 1e-4);
}

TEST(Codec, TorqueSaturatesInsteadOfWrapping) {
  for (const double torque : {5.0, -5.0}) {
    const CanFrame f = codec::command(1, codec::NodeMode::kTorque, true, false, 0, 0.0, torque);
    actuator_dbc_command_t m{};
    actuator_dbc_command_unpack(&m, f.data, f.len);
    EXPECT_EQ(m.torque_target, torque > 0 ? 32767 : -32767);
  }
}

TEST(Codec, NegativeGainsBecomeZero) {
  const CanFrame f = codec::impedance(1, -1.0, 0.012);
  actuator_dbc_impedance_config_t m{};
  actuator_dbc_impedance_config_unpack(&m, f.data, f.len);
  EXPECT_EQ(m.stiffness, 0);
  EXPECT_EQ(m.damping, 1200);
}

TEST(Codec, ClassifyRejectsShortFrames) {
  CanFrame f;
  f.id = PROTO_ID_TELEMETRY | 3U;
  f.len = 20;
  int node = 0;
  EXPECT_EQ(codec::classify(f, node), codec::Kind::kTelemetry);
  EXPECT_EQ(node, 3);
  f.len = 8;
  EXPECT_EQ(codec::classify(f, node), codec::Kind::kOther);
}
