// CanRobot against scripted drives in place of a bus.
#include <cmath>
#include <cstring>
#include <deque>

#include "common.hpp"
#include "hopstan/can_robot.hpp"
#include "hopstan/leg.hpp"

extern "C" {
#include "protocol.h"
#include "params.h"
}

using namespace hopstan;

namespace {

// Answers like four nodes: status, parameters and one frame per SYNC.
struct FakeBus : CanPort {
  std::deque<CanFrame> queue;
  double pos[4] = {0, 1.0, 2.0, 0.5};  // by node
  float kt[4] = {0, 0.1176F, 0.1176F, 0.08F};
  bool mute[5] = {};
  actuator_dbc_command_t command[4] = {};
  int impedance_frames = 0;
  float heartbeat_timeout = 0;

  void push(std::uint32_t id, std::uint8_t len, const std::uint8_t* data) {
    CanFrame f;
    f.id = id;
    f.len = len;
    std::copy(data, data + len, f.data);
    queue.push_back(f);
  }
  void telemetry(std::uint16_t sync) {
    std::uint8_t buf[64];
    for (std::uint32_t n = 1; n <= 3; ++n) {
      if (mute[n]) continue;
      actuator_dbc_telemetry_t t{};
      t.sync_counter = sync;
      t.position = static_cast<std::int32_t>(std::lround(pos[n] * 1e5));
      t.velocity = 100;
      t.iq = 2000;
      t.vbus = 2400;
      actuator_dbc_telemetry_pack(buf, &t, sizeof(buf));
      push(PROTO_ID_TELEMETRY | n, ACTUATOR_DBC_TELEMETRY_LENGTH, buf);
      actuator_dbc_node_status_t s{};
      s.calibrated = 1;
      s.state = 2;
      actuator_dbc_node_status_pack(buf, &s, sizeof(buf));
      push(PROTO_ID_NODE_STATUS | n, ACTUATOR_DBC_NODE_STATUS_LENGTH, buf);
    }
    if (mute[4]) return;
    actuator_dbc_imu_data_t i{};
    i.status = 3;
    i.sync_counter = sync;
    i.accel_x = 100;
    i.accel_z = 1000;
    i.gyro_y = 500;
    actuator_dbc_imu_data_pack(buf, &i, sizeof(buf));
    push(PROTO_ID_IMU_DATA | 4U, ACTUATOR_DBC_IMU_DATA_LENGTH, buf);
    actuator_dbc_boom_data_t b{};
    b.status = 7;
    b.sync_counter = sync;
    actuator_dbc_boom_data_pack(buf, &b, sizeof(buf));
    push(PROTO_ID_BOOM_DATA | 4U, ACTUATOR_DBC_BOOM_DATA_LENGTH, buf);
  }
  bool send(const CanFrame& f) override {
    const std::uint32_t node = f.id & PROTO_NODE_MASK, base = f.id & ~static_cast<std::uint32_t>(PROTO_NODE_MASK);
    if (f.id == PROTO_ID_SYNC) {
      actuator_dbc_sync_t s{};
      actuator_dbc_sync_unpack(&s, f.data, f.len);
      telemetry(s.sync_counter);
    } else if (f.id == PROTO_ID_HOST_HEARTBEAT) {
      if (queue.empty()) telemetry(0);
    } else if (base == PROTO_ID_COMMAND) {
      actuator_dbc_command_unpack(&command[node], f.data, f.len);
    } else if (base == PROTO_ID_IMPEDANCE_CONFIG) {
      ++impedance_frames;
    } else if (base == PROTO_ID_PARAM_REQ) {
      actuator_dbc_param_req_t r{};
      actuator_dbc_param_req_unpack(&r, f.data, f.len);
      if (r.param_id == PARAM_HB_TIMEOUT_MS) std::memcpy(&heartbeat_timeout, &r.value, 4);
      actuator_dbc_param_rsp_t a{};
      a.param_id = r.param_id;
      a.value = r.value;
      if (r.param_id == PARAM_KT) std::memcpy(&a.value, &kt[node], 4);
      std::uint8_t buf[64];
      actuator_dbc_param_rsp_pack(buf, &a, sizeof(buf));
      push(PROTO_ID_PARAM_RSP | node, ACTUATOR_DBC_PARAM_RSP_LENGTH, buf);
    }
    return true;
  }
  bool receive(CanFrame& f, std::int64_t) override {
    if (queue.empty()) return false;
    f = queue.front();
    queue.pop_front();
    return true;
  }
};

struct Rig {
  ParamFile file = nominal_file();
  FakeBus* bus = new FakeBus;
  ZeroPose zero;
  std::unique_ptr<CanRobot> robot;
  void open() { robot = std::make_unique<CanRobot>(std::unique_ptr<CanPort>(bus), file, zero, CanRobotOptions{}); }
  Vec2 pose() const {
    const Leg leg(Params::from(file));
    return leg.motor_from_joint(leg.inverse(Params::from(file).leg.r_min, 0.0));
  }
};

}  // namespace

TEST(CanRobot, AppliesZeroDirectionAndTurns) {
  Rig r;
  r.file.apply_override("hw.knee_dir=-1");
  r.zero.motor = {1.0, 2.0, 0.0};
  r.bus->pos[1] = 1.0 + 0.1;
  r.bus->pos[2] = 2.0 + 0.2 - 2.0 * M_PI;  // started one turn away
  r.open();
  r.robot->connect();
  SensorFrame f;
  ASSERT_TRUE(r.robot->read(f));
  EXPECT_NEAR(f.motor[kHip].pos, r.pose()[0] + 0.1, 2e-5);
  EXPECT_NEAR(f.motor[kKnee].pos, r.pose()[1] - 0.2, 2e-5);
  EXPECT_NEAR(f.motor[kKnee].vel, -1.0, 1e-6);
  EXPECT_NEAR(f.motor[kKnee].current, -2.0, 1e-6);
  EXPECT_NEAR(f.imu.ax, 0.1 * 9.80665, 1e-6);
  EXPECT_NEAR(f.imu.gyro, -0.6, 1e-6);
  EXPECT_FLOAT_EQ(r.bus->heartbeat_timeout, 20.0F);

  // Commanding the measured position gives back the raw encoder value.
  CommandFrame c{};
  c[kKnee] = {DriveMode::kImpedance, 0.3, f.motor[kKnee].pos, 1.0, 0.01};
  r.robot->write(c);
  EXPECT_NEAR(r.bus->command[2].position_target * 1e-5, r.bus->pos[2], 2e-5);
  EXPECT_NEAR(r.bus->command[2].torque_target * 1e-4, -0.3, 1e-6);
  EXPECT_EQ(r.bus->command[1].enable, 0);
}

TEST(CanRobot, SendsGainsOnlyWhenTheyChange) {
  Rig r;
  r.open();
  r.robot->connect();
  SensorFrame f;
  CommandFrame c{};
  c[kHip] = {DriveMode::kImpedance, 0.0, 0.0, 9.0, 0.12};
  for (int i = 0; i < 20; ++i) {
    r.robot->read(f);
    r.robot->write(c);
  }
  EXPECT_EQ(r.bus->impedance_frames, 1);
  c[kHip].kp = 5.0;
  r.robot->write(c);
  EXPECT_EQ(r.bus->impedance_frames, 2);
}

TEST(CanRobot, CountsMissingFramesAndKeepsTheLastValue) {
  Rig r;
  r.open();
  r.robot->connect();
  SensorFrame f;
  r.robot->read(f);
  const double before = f.motor[kKnee].pos;
  r.bus->mute[2] = r.bus->mute[4] = true;
  for (int i = 0; i < 3; ++i) r.robot->read(f);
  EXPECT_EQ(f.motor[kKnee].missed, 3);
  EXPECT_EQ(f.imu.missed, 3);
  EXPECT_EQ(f.motor[kHip].missed, 0);
  EXPECT_DOUBLE_EQ(f.motor[kKnee].pos, before);
  r.bus->mute[2] = false;
  r.robot->read(f);
  EXPECT_EQ(f.motor[kKnee].missed, 0);
}

TEST(CanRobot, RefusesTheWrongMotorProfile) {
  Rig r;
  r.bus->kt[1] = 0.05F;
  r.open();
  EXPECT_THROW(r.robot->connect(), std::runtime_error);
}

TEST(CanRobot, NamesTheMissingNode) {
  Rig r;
  r.bus->mute[3] = true;
  r.open();
  try {
    r.robot->connect();
    FAIL();
  } catch (const std::runtime_error& e) {
    EXPECT_NE(std::string(e.what()).find("wheel"), std::string::npos);
  }
}

TEST(CanRobot, ShutdownDisablesTheDrives) {
  Rig r;
  r.open();
  r.robot->connect();
  SensorFrame f;
  r.robot->read(f);
  CommandFrame c{};
  c[kHip] = {DriveMode::kTorque, 0.1, 0.0, 0.0, 0.0};
  r.robot->write(c);
  EXPECT_EQ(r.bus->command[1].enable, 1);
  r.robot->shutdown();
  EXPECT_EQ(r.bus->command[1].enable, 0);
}
