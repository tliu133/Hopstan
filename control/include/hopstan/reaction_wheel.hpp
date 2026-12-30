// Pitch control with the reaction wheel.
#pragma once

#include "hopstan/params.hpp"
#include "hopstan/types.hpp"

namespace hopstan {

enum class WheelMode {
  kActive,  // PD on the body pitch in flight, momentum dumping in stance
  kLocked,  // held at its position by the driver: same mass, no control
};

class ReactionWheel {
 public:
  ReactionWheel(const Params& p, WheelMode mode);

  // hip_reaction is the torque the leg drive exerts on the body in flight.
  MotorCommand flight(const BaseState& base, double pitch_target, double hip_reaction, const MotorState& wheel);
  // Slows the wheel down; body_torque() then tells the hip what to cancel.
  MotorCommand stance(const MotorState& wheel);
  // Torque on the body caused by the last command.
  double body_torque() const { return body_torque_; }
  WheelMode mode() const { return mode_; }

 private:
  MotorCommand torque_on_body(double torque, double wheel_speed);
  MotorCommand hold(const MotorState& wheel);

  ReactionParams cfg_;
  WheelMode mode_;
  double body_torque_ = 0.0;
  bool lock_set_ = false;
  double lock_pos_ = 0.0;
};

}  // namespace hopstan
