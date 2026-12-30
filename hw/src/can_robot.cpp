#include "hopstan/can_robot.hpp"

#include <algorithm>
#include <cerrno>
#include <cmath>
#include <ctime>
#include <fstream>
#include <stdexcept>

#include "hopstan/leg.hpp"

namespace hopstan {
namespace {

constexpr double kTwoPi = 2.0 * M_PI;
const char* const kMotorName[kNumMotors] = {"hip", "knee", "wheel"};

void sleep_until(std::int64_t t_ns) {
  const timespec ts{static_cast<time_t>(t_ns / 1000000000), static_cast<long>(t_ns % 1000000000)};
  while (::clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &ts, nullptr) == EINTR) {
  }
}

double wrap(double a) { return std::remainder(a, kTwoPi); }

double direction(const ParamFile& p, const std::string& key) {
  const double d = p.get(key);
  if (std::fabs(d) != 1.0) throw std::runtime_error(key + " must be +1 or -1");
  return d;
}

int axis(const ParamFile& p, const std::string& key) {
  const int a = static_cast<int>(p.get(key));
  if (std::abs(a) < 1 || std::abs(a) > 3) throw std::runtime_error(key + " must be 1..3 with a sign");
  return a;
}

double pick(const double (&v)[3], int signed_axis) {
  const double x = v[std::abs(signed_axis) - 1];
  return signed_axis > 0 ? x : -x;
}

}  // namespace

ZeroPose ZeroPose::load(const std::string& path) {
  const ParamFile f = ParamFile::load(path);
  ZeroPose z;
  z.motor = {f.get("zero.hip"), f.get("zero.knee"), 0.0};
  z.yaw = f.get("zero.yaw");
  z.elevation = f.get("zero.elevation");
  z.pitch = f.get("zero.pitch");
  return z;
}

void ZeroPose::save(const std::string& path) const {
  std::ofstream f(path);
  f << "# Raw encoder readings (rad) in the reference pose, written by hopstan_hw.\n[zero]\n";
  f << "hip = " << motor[kHip] << "\nknee = " << motor[kKnee] << "\nyaw = " << yaw
    << "\nelevation = " << elevation << "\npitch = " << pitch << "\n";
  if (!f) throw std::runtime_error("cannot write " + path);
}

CanRobot::CanRobot(std::unique_ptr<CanPort> port, const ParamFile& p, const ZeroPose& zero, CanRobotOptions options)
    : port_(std::move(port)), zero_(zero), options_(options), params_(Params::from(p)) {
  node_ = {static_cast<int>(p.get("hw.hip_node")), static_cast<int>(p.get("hw.knee_node")),
           static_cast<int>(p.get("hw.wheel_node"))};
  sensor_node_ = static_cast<int>(p.get("hw.sensor_node"));
  dir_ = {direction(p, "hw.hip_dir"), direction(p, "hw.knee_dir"), direction(p, "hw.wheel_dir")};
  kt_ = {p.get("leg_motor.kt"), p.get("leg_motor.kt"), p.get("wheel.kt")};
  imu_axis_ = {axis(p, "hw.imu_forward"), axis(p, "hw.imu_up"), axis(p, "hw.imu_pitch")};
  boom_dir_ = {direction(p, "hw.yaw_dir"), direction(p, "hw.elev_dir"), direction(p, "hw.pitch_dir")};
  collect_timeout_ = p.get("hw.collect_timeout");
  heartbeat_timeout_ms_ = p.get("hw.heartbeat_timeout_ms");
  boom_length_ = p.get("boom.length");
  pivot_height_ = p.get("boom.pivot_height");
  period_ns_ = static_cast<std::int64_t>(std::llround(p.get("timing.control_dt") * 1e9));
  const Vec2 qm = Leg(params_).motor_from_joint(Leg(params_).inverse(params_.leg.r_min, 0.0));
  pose_ = {qm[0], qm[1], 0.0};
}

CanRobot::~CanRobot() {
  try {
    shutdown();
  } catch (...) {  // the drives stop on the heartbeat timeout
  }
}

void CanRobot::send(const CanFrame& frame) {
  if (!port_->send(frame)) ++send_errors_;
}

void CanRobot::handle(const CanFrame& frame) {
  int node = 0;
  switch (codec::classify(frame, node)) {
    case codec::Kind::kTelemetry:
      for (int i = 0; i < kNumMotors; ++i) {
        if (node_[i] != node) continue;
        telemetry_[i] = codec::telemetry(frame);
        fresh_[i] = seen_[i] = true;
      }
      break;
    case codec::Kind::kImu:
      if (node == sensor_node_) {
        const codec::Imu m = codec::imu(frame);
        if (m.status == codec::kImuOk) {
          imu_ = m;
          imu_fresh_ = true;
        }
      }
      break;
    case codec::Kind::kBoom:
      if (node == sensor_node_) {
        boom_ = codec::boom(frame);
        boom_fresh_ = boom_seen_ = true;
      }
      break;
    case codec::Kind::kStatus:
      status_[node] = codec::node_status(frame);
      status_seen_[node] = true;
      break;
    case codec::Kind::kParam:
      reply_ = codec::param_reply(frame);
      reply_node_ = node;
      break;
    case codec::Kind::kOther:
      break;
  }
}

float CanRobot::request(int node, const CanFrame& frame, codec::Param id) {
  for (int attempt = 0; attempt < 5; ++attempt) {
    reply_node_ = 0;
    send(frame);
    const std::int64_t deadline = monotonic_ns() + 100000000;
    CanFrame f;
    while (port_->receive(f, deadline)) {
      handle(f);
      if (reply_node_ == node && reply_.id == static_cast<std::uint8_t>(id)) {
        if (reply_.status != 0) {
          throw std::runtime_error("node " + std::to_string(node) + " rejected parameter " +
                                   std::to_string(reply_.id));
        }
        return reply_.value;
      }
      if (monotonic_ns() > deadline) break;
    }
  }
  throw std::runtime_error("node " + std::to_string(node) + " does not answer");
}

void CanRobot::connect() {
  // Node status arrives a few times per second.
  const std::int64_t deadline = monotonic_ns() + 3000000000;
  auto missing = [this] {
    std::string list;
    for (int i = 0; i < kNumMotors; ++i) {
      if (used(i) && !(status_seen_[node_[i]] && seen_[i])) list += std::string(" ") + kMotorName[i];
    }
    if (options_.use_sensor && !imu_fresh_) list += " imu";
    return list;
  };
  CanFrame f;
  while (!missing().empty() && monotonic_ns() < deadline) {
    send(codec::heartbeat(seq_++));
    const std::int64_t slice = monotonic_ns() + 5000000;
    while (port_->receive(f, slice)) {
      handle(f);
      if (monotonic_ns() > slice) break;
    }
  }
  if (!missing().empty()) throw std::runtime_error("no data from:" + missing());

  for (int i = 0; i < kNumMotors; ++i) {
    if (!used(i)) continue;
    const codec::NodeStatus& s = status_[node_[i]];
    const std::string name = std::string(kMotorName[i]) + " drive";
    if (s.bootloader) throw std::runtime_error(name + " is in the boot loader");
    if (options_.enable_drives) {
      if (!s.calibrated) throw std::runtime_error(name + " is not calibrated");
      const double kt = request(node_[i], codec::param_get(node_[i], codec::Param::kKt), codec::Param::kKt);
      if (std::fabs(kt - kt_[i]) > 0.02 * kt_[i]) {
        throw std::runtime_error(name + " uses kt " + std::to_string(kt) + ", the parameter file " +
                                 std::to_string(kt_[i]) + ": check its motor_profile");
      }
      request(node_[i],
              codec::param_set(node_[i], codec::Param::kHeartbeatTimeoutMs, static_cast<float>(heartbeat_timeout_ms_)),
              codec::Param::kHeartbeatTimeoutMs);
      send(codec::heartbeat(seq_++));
      send(codec::command(node_[i], codec::NodeMode::kIdle, false, true, seq_, 0.0, 0.0));
    }
    // The encoders are absolute within one motor turn. The leg starts near the
    // reference pose, so the closest turn is the right one.
    const double delta = telemetry_[i].pos - zero_.motor[i];
    offset_[i] = telemetry_[i].pos - wrap(delta);
  }
  start_ns_ = 0;
}

bool CanRobot::complete() const {
  for (int i = 0; i < kNumMotors; ++i) {
    if (used(i) && !(fresh_[i] && telemetry_[i].sync == sync_)) return false;
  }
  return !options_.use_sensor || (imu_fresh_ && imu_.sync == sync_ && boom_fresh_ && boom_.sync == sync_);
}

bool CanRobot::read(SensorFrame& frame) {
  std::int64_t now = monotonic_ns();
  if (start_ns_ == 0) {
    start_ns_ = next_tick_ns_ = last_tick_ns_ = now;
  }
  next_tick_ns_ += period_ns_;
  if (now > next_tick_ns_) {  // late: skip ticks instead of catching up in a burst
    ++overruns_;
    next_tick_ns_ = now;
  }
  sleep_until(next_tick_ns_);

  // Frames that arrived after the previous deadline still update the state.
  CanFrame f;
  fresh_.fill(false);
  imu_fresh_ = boom_fresh_ = false;
  while (port_->receive(f, 0)) handle(f);

  const std::int64_t tick = monotonic_ns();
  period_ = static_cast<double>(tick - last_tick_ns_) * 1e-9;
  last_tick_ns_ = tick;
  ++sync_;
  send(codec::sync(sync_, static_cast<std::uint32_t>(tick / 1000)));
  if (sync_ % 4 == 0) send(codec::heartbeat(seq_));

  const std::int64_t deadline = tick + static_cast<std::int64_t>(collect_timeout_ * 1e9);
  while (!complete() && port_->receive(f, deadline)) handle(f);
  collect_time_ = static_cast<double>(monotonic_ns() - tick) * 1e-9;

  frame = last_;
  frame.t = static_cast<double>(tick - start_ns_) * 1e-9;
  for (int i = 0; i < kNumMotors; ++i) {
    MotorState& m = frame.motor[i];
    if (!used(i)) continue;
    if (!fresh_[i]) {
      ++m.missed;
      continue;
    }
    const codec::Telemetry& t = telemetry_[i];
    m.pos = dir_[i] * (t.pos - offset_[i]) + pose_[i];
    m.vel = dir_[i] * t.vel;
    m.current = dir_[i] * t.iq;
    m.vbus = t.vbus;
    m.temperature = t.temperature;
    m.fault = t.state == codec::kStateFault ? t.fault : 0;
    m.missed = 0;
  }
  if (options_.use_sensor) {
    if (imu_fresh_) {
      frame.imu.ax = pick(imu_.accel, imu_axis_[0]);
      frame.imu.az = pick(imu_.accel, imu_axis_[1]);
      frame.imu.gyro = pick(imu_.gyro, imu_axis_[2]);
      frame.imu.missed = 0;
    } else {
      ++frame.imu.missed;
    }
    frame.boom.valid = boom_fresh_ && boom_.status == 7;
    if (frame.boom.valid) {
      frame.boom.yaw = boom_dir_[0] * (boom_.yaw - zero_.yaw);
      frame.boom.elevation = std::asin((params_.leg.r_min + params_.leg.foot_radius - pivot_height_) / boom_length_) +
                             boom_dir_[1] * wrap(boom_.elevation - zero_.elevation);
      frame.boom.pitch = boom_dir_[2] * wrap(boom_.pitch - zero_.pitch);
    }
  }
  const double dt = frame.t - last_.t;
  last_ = frame;
  if (frame.boom.valid && dt > 0.0) update_boom(dt);
  return true;
}

void CanRobot::update_boom(double dt) {
  const BoomSample& b = last_.boom;
  if (boom_primed_) {
    // 12-bit encoders: the raw difference is noise, filter at about 30 Hz.
    const double a = std::min(1.0, dt / 0.005);
    const double c = boom_length_ * std::cos(b.elevation);
    boom_state_.vx += a * (c * (b.yaw - last_yaw_) / dt - boom_state_.vx);
    boom_state_.vz += a * (c * (b.elevation - last_elevation_) / dt - boom_state_.vz);
    boom_state_.pitch_rate += a * ((b.pitch - last_pitch_) / dt - boom_state_.pitch_rate);
  }
  boom_state_.z = pivot_height_ + boom_length_ * std::sin(b.elevation);
  boom_state_.pitch = b.pitch;
  last_yaw_ = b.yaw;
  last_elevation_ = b.elevation;
  last_pitch_ = b.pitch;
  boom_primed_ = true;
}

void CanRobot::write(const CommandFrame& command) {
  if (!options_.enable_drives) return;
  ++seq_;
  for (int i = 0; i < kNumMotors; ++i) {
    if (!used(i)) continue;
    const MotorCommand& c = command[i];
    if (c.mode == DriveMode::kImpedance && (!gains_valid_ || c.kp != kp_[i] || c.kd != kd_[i])) {
      send(codec::impedance(node_[i], c.kp, c.kd));
      kp_[i] = c.kp;
      kd_[i] = c.kd;
    }
    const codec::NodeMode mode = c.mode == DriveMode::kImpedance ? codec::NodeMode::kImpedance
                                 : c.mode == DriveMode::kTorque  ? codec::NodeMode::kTorque
                                                                 : codec::NodeMode::kIdle;
    const double pos = dir_[i] * (c.pos - pose_[i]) + offset_[i];
    send(codec::command(node_[i], mode, c.mode != DriveMode::kOff, false, seq_, pos, dir_[i] * c.torque));
  }
  // Repeat the gains once per second in case a frame was lost.
  gains_valid_ = sync_ % 1000 != 0;
}

void CanRobot::shutdown() {
  if (!options_.enable_drives) return;
  for (int repeat = 0; repeat < 3; ++repeat) {
    for (int i = 0; i < kNumMotors; ++i) {
      if (used(i)) send(codec::command(node_[i], codec::NodeMode::kIdle, false, false, ++seq_, 0.0, 0.0));
    }
  }
}

ZeroPose CanRobot::raw_pose() const {
  ZeroPose z;
  for (int i = 0; i < kNumMotors; ++i) z.motor[i] = wrap(telemetry_[i].pos);
  z.yaw = boom_.yaw;
  z.elevation = boom_.elevation;
  z.pitch = boom_.pitch;
  return z;
}

}  // namespace hopstan
