// Complete 1 kHz controller: sensors in, motor commands out.
#pragma once

#include <memory>

#include "hopstan/estimator.hpp"
#include "hopstan/leg.hpp"
#include "hopstan/params.hpp"
#include "hopstan/raibert.hpp"
#include "hopstan/reaction_wheel.hpp"
#include "hopstan/safety.hpp"
#include "hopstan/state_machine.hpp"
#include "hopstan/types.hpp"

namespace hopstan {

enum class EstimatorKind { kUkf, kEkf };

// What the leg does. Stand and squat need the boom to be held against yaw:
// a point foot cannot balance the robot.
enum class Behavior {
  kHold,   // impedance hold at the touchdown pose, waiting for the drop
  kStand,  // virtual spring at the touchdown length
  kSquat,  // virtual spring with a slowly moving rest length
  kDrop,   // passive landing: spring and damper only, no thrust, no swing plan
  kHop,
};

struct Status {
  double t = 0.0;
  Phase phase = Phase::kFlight;
  int hops = 0;
  BaseState estimate;
  PolarLeg leg;
  double axial_force = 0.0;     // from the measured currents
  double thrust = 0.0;
  double height_target = 0.0;   // ramped set-points
  double speed_target = 0.0;
  double last_apex = 0.0;       // foot clearance of the last completed apex
  double loss_estimate = 0.0;
  Trip trip = Trip::kNone;
};

class Controller {
 public:
  Controller(const Params& p, WheelMode wheel, EstimatorKind estimator = EstimatorKind::kUkf);

  void set_behavior(Behavior b);
  void set_targets(const Targets& t) { targets_ = t; }
  // Height of the hip above the ground while the robot is held for the drop.
  void start(double hip_height, double start_target_height);

  // For tests and tuning: run on the true state instead of the estimate.
  void use_external_state(const BaseState& state) { external_ = state; has_external_ = true; }

  CommandFrame update(const SensorFrame& frame);
  void stop() { safety_.trip(Trip::kOperator); }

  const Status& status() const { return status_; }
  const Estimator& estimator() const { return *estimator_; }

 private:
  CommandFrame impedance(const PolarLeg& ref) const;
  CommandFrame stance_command(const Vec2& q, const BaseState& base, double thrust, const MotorState& wheel);
  CommandFrame supported(const Vec2& q, const BaseState& base, double rest_length);
  void track_apex(const BaseState& base);

  Params p_;
  Leg leg_;
  std::unique_ptr<Estimator> estimator_;
  HopStateMachine machine_;
  HeightController height_;
  StanceController stance_;
  SwingPlanner swing_;
  ReactionWheel wheel_;
  SafetyMonitor safety_;

  Behavior behavior_ = Behavior::kHold;
  Targets targets_;
  Status status_;
  BaseState external_;
  bool has_external_ = false;
  bool primed_ = false;     // first frame seen
  bool falling_ = false;    // apex of the current flight already evaluated
  double height_cmd_ = 0.0, speed_cmd_ = 0.0;
  double thrust_ = 0.0;
  double start_height_ = 0.0;
  double behavior_start_ = 0.0;
  double last_t_ = 0.0;
  PolarLeg hold_from_;
  CommandFrame last_command_{};
};

}  // namespace hopstan
