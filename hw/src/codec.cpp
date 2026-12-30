#include "hopstan/codec.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>

extern "C" {
#include "protocol.h"
#include "params.h"
}

namespace hopstan::codec {
namespace {

static_assert(static_cast<int>(NodeMode::kTorque) == MODE_TORQUE);
static_assert(static_cast<int>(NodeMode::kImpedance) == MODE_IMPEDANCE);
static_assert(static_cast<int>(Param::kIqLimit) == PARAM_IQ_LIMIT);
static_assert(static_cast<int>(Param::kHeartbeatTimeoutMs) == PARAM_HB_TIMEOUT_MS);
static_assert(static_cast<int>(Param::kKt) == PARAM_KT);

constexpr double kG = 9.80665;

// Saturates instead of wrapping around: a wrapped torque would change sign.
template <typename T>
T quantize(double value, double scale, double lo, double hi) {
  return static_cast<T>(std::clamp(std::round(value / scale), lo, hi));
}

template <typename Msg, typename Pack>
CanFrame pack(std::uint32_t base, int node, std::uint8_t len, const Msg& m, Pack fn) {
  CanFrame f;
  f.id = proto_id(base, static_cast<std::uint8_t>(node));
  f.len = len;
  fn(f.data, &m, sizeof(f.data));
  return f;
}

CanFrame param(int node, std::uint8_t op, Param id, float value) {
  actuator_dbc_param_req_t m{};
  m.op = op;
  m.param_id = static_cast<std::uint8_t>(id);
  std::memcpy(&m.value, &value, sizeof(value));
  return pack(PROTO_ID_PARAM_REQ, node, ACTUATOR_DBC_PARAM_REQ_LENGTH, m, actuator_dbc_param_req_pack);
}

}  // namespace

CanFrame sync(std::uint16_t counter, std::uint32_t time_us) {
  actuator_dbc_sync_t m{};
  m.sync_counter = counter;
  m.host_time_us = time_us;
  return pack(PROTO_ID_SYNC, 0, ACTUATOR_DBC_SYNC_LENGTH, m, actuator_dbc_sync_pack);
}

CanFrame heartbeat(std::uint8_t counter) {
  actuator_dbc_host_heartbeat_t m{};
  m.counter = counter;
  return pack(PROTO_ID_HOST_HEARTBEAT, 0, ACTUATOR_DBC_HOST_HEARTBEAT_LENGTH, m, actuator_dbc_host_heartbeat_pack);
}

CanFrame command(int node, NodeMode mode, bool enable, bool clear_fault, std::uint8_t seq, double pos,
                 double torque) {
  actuator_dbc_command_t m{};
  m.mode = static_cast<std::uint8_t>(mode);
  m.enable = enable ? 1 : 0;
  m.clear_fault = clear_fault ? 1 : 0;
  m.seq = seq;
  m.position_target = quantize<std::int32_t>(pos, CJ_SCALE_COMMAND_POSITION_TARGET, -2147483647.0, 2147483647.0);
  m.torque_target = quantize<std::int16_t>(torque, CJ_SCALE_COMMAND_TORQUE_TARGET, -32767.0, 32767.0);
  m.current_limit = 0;  // the limit configured on the drive
  return pack(PROTO_ID_COMMAND, node, ACTUATOR_DBC_COMMAND_LENGTH, m, actuator_dbc_command_pack);
}

CanFrame impedance(int node, double kp, double kd) {
  actuator_dbc_impedance_config_t m{};
  m.stiffness = quantize<std::uint16_t>(kp, CJ_SCALE_IMPEDANCE_CONFIG_STIFFNESS, 0.0, 65535.0);
  m.damping = quantize<std::uint16_t>(kd, CJ_SCALE_IMPEDANCE_CONFIG_DAMPING, 0.0, 65535.0);
  return pack(PROTO_ID_IMPEDANCE_CONFIG, node, ACTUATOR_DBC_IMPEDANCE_CONFIG_LENGTH, m,
              actuator_dbc_impedance_config_pack);
}

CanFrame param_get(int node, Param id) { return param(node, PROTO_PARAM_GET, id, 0.0F); }
CanFrame param_set(int node, Param id, float value) { return param(node, PROTO_PARAM_SET, id, value); }

Kind classify(const CanFrame& frame, int& node) {
  node = static_cast<int>(frame.id & PROTO_NODE_MASK);
  switch (frame.id & ~static_cast<std::uint32_t>(PROTO_NODE_MASK)) {
    case PROTO_ID_TELEMETRY: return frame.len >= ACTUATOR_DBC_TELEMETRY_LENGTH ? Kind::kTelemetry : Kind::kOther;
    case PROTO_ID_IMU_DATA: return frame.len >= ACTUATOR_DBC_IMU_DATA_LENGTH ? Kind::kImu : Kind::kOther;
    case PROTO_ID_BOOM_DATA: return frame.len >= ACTUATOR_DBC_BOOM_DATA_LENGTH ? Kind::kBoom : Kind::kOther;
    case PROTO_ID_NODE_STATUS: return frame.len >= ACTUATOR_DBC_NODE_STATUS_LENGTH ? Kind::kStatus : Kind::kOther;
    case PROTO_ID_PARAM_RSP: return frame.len >= ACTUATOR_DBC_PARAM_RSP_LENGTH ? Kind::kParam : Kind::kOther;
    default: return Kind::kOther;
  }
}

Telemetry telemetry(const CanFrame& frame) {
  actuator_dbc_telemetry_t m{};
  actuator_dbc_telemetry_unpack(&m, frame.data, frame.len);
  Telemetry t;
  t.sync = m.sync_counter;
  t.fault = m.fault_code;
  t.state = m.state;
  t.mode = m.mode;
  t.pos = m.position * static_cast<double>(CJ_SCALE_TELEMETRY_POSITION);
  t.vel = m.velocity * static_cast<double>(CJ_SCALE_TELEMETRY_VELOCITY);
  t.iq = m.iq * static_cast<double>(CJ_SCALE_TELEMETRY_IQ);
  t.vbus = m.vbus * static_cast<double>(CJ_SCALE_TELEMETRY_VBUS);
  t.temperature = m.temperature * static_cast<double>(CJ_SCALE_TELEMETRY_TEMPERATURE);
  return t;
}

Imu imu(const CanFrame& frame) {
  actuator_dbc_imu_data_t m{};
  actuator_dbc_imu_data_unpack(&m, frame.data, frame.len);
  Imu r;
  r.sync = m.sync_counter;
  r.status = m.status;
  const double a = kG * static_cast<double>(CJ_SCALE_IMU_DATA_ACCEL_X);
  const double g = static_cast<double>(CJ_SCALE_IMU_DATA_GYRO_X);
  r.accel[0] = a * m.accel_x;
  r.accel[1] = a * m.accel_y;
  r.accel[2] = a * m.accel_z;
  r.gyro[0] = g * m.gyro_x;
  r.gyro[1] = g * m.gyro_y;
  r.gyro[2] = g * m.gyro_z;
  return r;
}

Boom boom(const CanFrame& frame) {
  actuator_dbc_boom_data_t m{};
  actuator_dbc_boom_data_unpack(&m, frame.data, frame.len);
  Boom r;
  r.sync = m.sync_counter;
  r.status = m.status;
  r.yaw = m.yaw * static_cast<double>(CJ_SCALE_BOOM_DATA_YAW);
  r.elevation = m.elevation * static_cast<double>(CJ_SCALE_BOOM_DATA_ELEVATION);
  r.pitch = m.pitch * static_cast<double>(CJ_SCALE_BOOM_DATA_PITCH);
  return r;
}

NodeStatus node_status(const CanFrame& frame) {
  actuator_dbc_node_status_t m{};
  actuator_dbc_node_status_unpack(&m, frame.data, frame.len);
  return {m.state, m.fault_code, m.calibrated != 0, m.in_bootloader != 0};
}

ParamReply param_reply(const CanFrame& frame) {
  actuator_dbc_param_rsp_t m{};
  actuator_dbc_param_rsp_unpack(&m, frame.data, frame.len);
  ParamReply r;
  r.status = m.status;
  r.id = m.param_id;
  std::memcpy(&r.value, &m.value, sizeof(r.value));
  return r;
}

}  // namespace hopstan::codec
