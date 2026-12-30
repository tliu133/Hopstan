#include "hopstan/safety.hpp"

#include <algorithm>
#include <cmath>

namespace hopstan {
namespace {
// A limit has to be exceeded for this many cycles, so that a single corrupted
// sample does not stop the robot.
constexpr int kLimitCycles = 3;
// The robot is switched on with the leg folded against its stop, outside the
// soft limits. They apply once the leg has entered them, at the latest after
// this time.
constexpr double kLimitGrace = 1.0;  // s
}  // namespace

const char* to_string(Trip trip) {
  switch (trip) {
    case Trip::kNone: return "none";
    case Trip::kJointLimit: return "joint limit";
    case Trip::kCurrent: return "rms current";
    case Trip::kPitch: return "pitch";
    case Trip::kTelemetry: return "telemetry lost";
    case Trip::kDriveFault: return "drive fault";
    case Trip::kOperator: return "operator stop";
  }
  return "?";
}

SafetyMonitor::SafetyMonitor(const Params& p)
    : cfg_(p.safety),
      r_low_(p.leg.r_min + p.safety.soft_limit_margin),
      r_high_(p.leg.r_max - p.safety.soft_limit_margin) {}

void SafetyMonitor::trip(Trip reason) {
  if (trip_ == Trip::kNone) trip_ = reason;
}

double SafetyMonitor::rms_current(int motor) const { return std::sqrt(i2_[motor]); }

Trip SafetyMonitor::check(const SensorFrame& f, const PolarLeg& leg, double pitch, double dt) {
  const double alpha = std::min(dt / cfg_.rms_time_constant, 1.0);
  bool lost = f.imu.missed > cfg_.max_missed_frames;
  bool fault = false, hot = false;
  for (int i = 0; i < kNumMotors; ++i) {
    const MotorState& m = f.motor[i];
    i2_[i] += alpha * (m.current * m.current - i2_[i]);
    lost = lost || m.missed > cfg_.max_missed_frames;
    fault = fault || m.fault != 0;
    hot = hot || (i != kWheel && rms_current(i) > cfg_.rms_current_limit);
  }
  const bool outside = leg.r < r_low_ || leg.r > r_high_ || std::abs(leg.angle) > cfg_.hip_limit;
  running_time_ += dt;
  limits_armed_ = limits_armed_ || !outside || running_time_ > kLimitGrace;
  limit_count_ = outside && limits_armed_ ? limit_count_ + 1 : 0;

  if (fault) trip(Trip::kDriveFault);
  if (lost) trip(Trip::kTelemetry);
  if (!(std::abs(pitch) <= cfg_.max_pitch)) trip(Trip::kPitch);  // also catches NaN
  if (hot) trip(Trip::kCurrent);
  if (limit_count_ >= kLimitCycles) trip(Trip::kJointLimit);
  return trip_;
}

CommandFrame SafetyMonitor::damping_command() const {
  CommandFrame cmd{};
  for (int i : {kHip, kKnee}) {
    cmd[i].mode = DriveMode::kImpedance;
    cmd[i].kd = cfg_.damping_gain;
  }
  return cmd;
}

}  // namespace hopstan
