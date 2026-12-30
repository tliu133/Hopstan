// RobotIo over CAN-FD: three drives and the sensor node.
#pragma once

#include <array>
#include <cstdint>
#include <memory>
#include <string>

#include "hopstan/can_port.hpp"
#include "hopstan/codec.hpp"
#include "hopstan/params.hpp"
#include "hopstan/types.hpp"

namespace hopstan {

// Encoder readings in the reference pose: leg folded against its stop and
// pointing straight down, body level, foot on the ground.
struct ZeroPose {
  std::array<double, kNumMotors> motor{};
  double yaw = 0.0, elevation = 0.0, pitch = 0.0;

  static ZeroPose load(const std::string& path);
  void save(const std::string& path) const;
};

struct CanRobotOptions {
  bool use_wheel = true;
  bool use_sensor = true;    // IMU and boom node
  bool enable_drives = true;  // false: listen only
};

class CanRobot : public RobotIo {
 public:
  CanRobot(std::unique_ptr<CanPort> port, const ParamFile& params, const ZeroPose& zero, CanRobotOptions options);
  ~CanRobot() override;

  // Waits for every node, checks its state and torque constant and shortens
  // the heartbeat timeout. Throws with the reason if the robot is not ready.
  void connect();
  // Next 1 ms tick: SYNC, heartbeat, then one frame from every node.
  bool read(SensorFrame& frame) override;
  void write(const CommandFrame& command) override;
  void shutdown();

  BaseState boom_state() const { return boom_state_; }
  // Unprocessed encoder readings, to record a ZeroPose.
  ZeroPose raw_pose() const;
  double period() const { return period_; }              // measured, s
  double collect_time() const { return collect_time_; }  // SYNC to last frame, s
  std::size_t overruns() const { return overruns_; }
  std::size_t send_errors() const { return send_errors_; }

 private:
  void handle(const CanFrame& frame);
  bool complete() const;
  void send(const CanFrame& frame);
  float request(int node, const CanFrame& frame, codec::Param id);
  void update_boom(double dt);
  bool used(int motor) const { return motor != kWheel || options_.use_wheel; }

  std::unique_ptr<CanPort> port_;
  ZeroPose zero_;
  CanRobotOptions options_;
  Params params_;
  double boom_length_, pivot_height_;
  std::array<int, kNumMotors> node_{};
  std::array<double, kNumMotors> dir_{};
  std::array<double, kNumMotors> kt_{};
  std::array<double, kNumMotors> pose_{};    // motor angle in the reference pose
  std::array<double, kNumMotors> offset_{};  // includes the turn chosen at start
  int sensor_node_;
  std::array<int, 3> imu_axis_{};  // forward, up, pitch
  std::array<double, 3> boom_dir_{};
  double collect_timeout_, heartbeat_timeout_ms_;
  std::int64_t period_ns_;

  std::array<codec::Telemetry, kNumMotors> telemetry_{};
  std::array<bool, kNumMotors> fresh_{}, seen_{};
  codec::Imu imu_;
  codec::Boom boom_;
  bool imu_fresh_ = false, boom_fresh_ = false, boom_seen_ = false;
  std::array<codec::NodeStatus, 32> status_{};
  std::array<bool, 32> status_seen_{};
  codec::ParamReply reply_;
  int reply_node_ = 0;

  SensorFrame last_;
  std::array<double, kNumMotors> kp_{}, kd_{};
  bool gains_valid_ = false;
  std::uint16_t sync_ = 0;
  std::uint8_t seq_ = 0;
  std::int64_t start_ns_ = 0, next_tick_ns_ = 0, last_tick_ns_ = 0;
  double period_ = 0.0, collect_time_ = 0.0;
  std::size_t overruns_ = 0, send_errors_ = 0;
  BaseState boom_state_;
  double last_yaw_ = 0.0, last_elevation_ = 0.0, last_pitch_ = 0.0;
  bool boom_primed_ = false;
};

}  // namespace hopstan
