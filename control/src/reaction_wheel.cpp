#include "hopstan/reaction_wheel.hpp"

#include <algorithm>

namespace hopstan {
namespace {
constexpr double kLockStiffness = 0.6;  // N*m/rad
constexpr double kLockDamping = 0.012;  // N*m*s/rad
}  // namespace

ReactionWheel::ReactionWheel(const Params& p, WheelMode mode) : cfg_(p.reaction), mode_(mode) {}

MotorCommand ReactionWheel::torque_on_body(double torque, double wheel_speed) {
  double motor = std::clamp(-torque, -cfg_.torque_limit, cfg_.torque_limit);
  // At the speed limit only torque that slows the wheel down is allowed.
  if (wheel_speed > cfg_.speed_limit) motor = std::min(motor, 0.0);
  if (wheel_speed < -cfg_.speed_limit) motor = std::max(motor, 0.0);
  body_torque_ = -motor;
  MotorCommand cmd;
  cmd.mode = DriveMode::kTorque;
  cmd.torque = motor;
  return cmd;
}

MotorCommand ReactionWheel::hold(const MotorState& wheel) {
  if (!lock_set_) {
    lock_pos_ = wheel.pos;
    lock_set_ = true;
  }
  body_torque_ = 0.0;
  return {DriveMode::kImpedance, 0.0, lock_pos_, kLockStiffness, kLockDamping};
}

MotorCommand ReactionWheel::flight(const BaseState& base, double pitch_target, double hip_reaction,
                                   const MotorState& wheel) {
  if (mode_ == WheelMode::kLocked) return hold(wheel);
  const double torque = -cfg_.kp * (base.pitch - pitch_target) - cfg_.kd * base.pitch_rate -
                        cfg_.swing_feedforward * hip_reaction;
  return torque_on_body(torque, wheel.vel);
}

MotorCommand ReactionWheel::stance(const MotorState& wheel) {
  if (mode_ == WheelMode::kLocked) return hold(wheel);
  return torque_on_body(cfg_.desaturation * wheel.vel, wheel.vel);
}

}  // namespace hopstan
