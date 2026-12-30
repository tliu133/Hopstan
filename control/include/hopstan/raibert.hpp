// Raibert-style three-part hopping control: energy injection for the height,
// foot placement for the speed, hip torque in stance for the pitch.
#pragma once

#include "hopstan/leg.hpp"
#include "hopstan/params.hpp"
#include "hopstan/state_machine.hpp"
#include "hopstan/types.hpp"

namespace hopstan {

// Once-per-hop PI control of the apex height, in units of energy.
class HeightController {
 public:
  explicit HeightController(const Params& p);
  // Apex reached: compare with the target of that hop.
  void on_apex(double measured_height, double target_height);
  // Thrust for the coming extension over the given stroke.
  double thrust(double stroke, double next_target) const;
  double loss_estimate() const { return loss_; }

 private:
  HopperParams cfg_;
  double weight_;
  double loss_;
  double last_height_ = 0.0;
};

struct StanceOutput {
  Vec2 joint_torque;
  double axial_force;
  double leg_torque;
};

class StanceController {
 public:
  explicit StanceController(const Params& p);
  // body_moment_offload is a torque on the body supplied by something else (the
  // wheel being slowed down) that the hip has to cancel.
  StanceOutput compute(const Vec2& q, const PolarLeg& leg, const BaseState& base, double thrust,
                       double pitch_target, double body_moment_offload) const;

 private:
  HopperParams cfg_;
  Leg leg_;
  double r0_, damping_, friction_;
};

// Swing trajectory of the virtual leg between liftoff and touchdown.
class SwingPlanner {
 public:
  explicit SwingPlanner(const Params& p);
  void start(double t, const PolarLeg& leg, const BaseState& base);
  // Once per hop: integrates the speed error into a foot placement trim.
  void on_apex(double vx, double vx_target);
  // World-frame leg angle for the next touchdown.
  double touchdown_angle(double vx, double vx_target, double stance_time) const;
  // Body-frame leg set-point at time t.
  PolarLeg reference(double t, const BaseState& base, double touchdown_angle_world) const;
  double flight_time() const { return flight_time_; }

 private:
  HopperParams cfg_;
  double r0_, foot_radius_;
  double t0_ = 0.0, flight_time_ = 0.3;
  double trim_ = 0.0;
  PolarLeg start_;
};

}  // namespace hopstan
