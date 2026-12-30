// Typed encoding of the actuator protocol. The bit layouts come from the code
// that canfd-joint-actuator generates from its actuator.dbc.
#pragma once

#include <cstdint>

#include "hopstan/can_port.hpp"

namespace hopstan::codec {

enum class NodeMode : std::uint8_t { kIdle = 0, kTorque = 3, kImpedance = 4 };
enum class Param : std::uint8_t { kIqLimit = 7, kHeartbeatTimeoutMs = 18, kKt = 20 };

struct Telemetry {
  std::uint16_t sync = 0, fault = 0;
  std::uint8_t state = 0, mode = 0;
  double pos = 0, vel = 0, iq = 0, vbus = 0, temperature = 0;
};
struct Imu {
  std::uint16_t sync = 0;
  std::uint8_t status = 0;  // bit 0 accelerometer, bit 1 gyroscope
  double accel[3] = {}, gyro[3] = {};  // m/s^2, rad/s
};
struct Boom {
  std::uint16_t sync = 0;
  std::uint8_t status = 0;  // one bit per encoder
  double yaw = 0, elevation = 0, pitch = 0;
};
struct NodeStatus {
  std::uint8_t state = 0;
  std::uint16_t fault = 0;
  bool calibrated = false, bootloader = false;
};
struct ParamReply {
  std::uint8_t status = 0, id = 0;
  float value = 0.0F;
};

inline constexpr std::uint8_t kStateRun = 3, kStateFault = 4;
inline constexpr std::uint8_t kImuOk = 3;

CanFrame sync(std::uint16_t counter, std::uint32_t time_us);
CanFrame heartbeat(std::uint8_t counter);
CanFrame command(int node, NodeMode mode, bool enable, bool clear_fault, std::uint8_t seq, double pos, double torque);
CanFrame impedance(int node, double kp, double kd);
CanFrame param_get(int node, Param id);
CanFrame param_set(int node, Param id, float value);

enum class Kind { kOther, kTelemetry, kImu, kBoom, kStatus, kParam };
// Message type and sender of a received frame.
Kind classify(const CanFrame& frame, int& node);

Telemetry telemetry(const CanFrame& frame);
Imu imu(const CanFrame& frame);
Boom boom(const CanFrame& frame);
NodeStatus node_status(const CanFrame& frame);
ParamReply param_reply(const CanFrame& frame);

}  // namespace hopstan::codec
