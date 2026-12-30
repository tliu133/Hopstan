// Conditions that end hopping. A trip is latched until the program restarts.
#pragma once

#include <array>
#include <string>

#include "hopstan/leg.hpp"
#include "hopstan/params.hpp"
#include "hopstan/types.hpp"

namespace hopstan {

enum class Trip { kNone = 0, kJointLimit, kCurrent, kPitch, kTelemetry, kDriveFault, kOperator };

const char* to_string(Trip trip);

class SafetyMonitor {
 public:
  explicit SafetyMonitor(const Params& p);
  Trip check(const SensorFrame& frame, const PolarLeg& leg, double pitch, double dt);
  void trip(Trip reason);
  Trip tripped() const { return trip_; }
  // Pure damping on the leg motors, wheel off.
  CommandFrame damping_command() const;
  double rms_current(int motor) const;

 private:
  SafetyParams cfg_;
  double r_low_, r_high_;
  std::array<double, kNumMotors> i2_{};
  int limit_count_ = 0;
  bool limits_armed_ = false;
  double running_time_ = 0.0;
  Trip trip_ = Trip::kNone;
};

}  // namespace hopstan
