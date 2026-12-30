#include "hopstan/state_machine.hpp"

#include <cmath>

namespace hopstan {

HopStateMachine::HopStateMachine(const Params& p)
    : cfg_(p.hopper),
      r_touchdown_(p.leg.r_touchdown),
      // Half a period of the spring-mass system, before the first measurement.
      last_stance_time_(M_PI * std::sqrt(p.supported_mass() / p.hopper.stiffness)) {}

void HopStateMachine::reset(double t) {
  enter(Phase::kFlight, t);
  liftoff_time_ = t;
  hops_ = 0;
}

void HopStateMachine::enter(Phase next, double t) {
  phase_ = next;
  phase_start_ = t;
}

PhaseEvents HopStateMachine::update(const PhaseInput& in) {
  PhaseEvents ev;
  const double elapsed = in.t - phase_start_;
  switch (phase_) {
    case Phase::kFlight: {
      const bool compressed = in.r_command - in.r > cfg_.touchdown_compression;
      const bool loaded = in.axial_force > cfg_.touchdown_force;
      if (elapsed >= cfg_.min_flight_time && in.vz < 0.0 && (compressed || loaded)) {
        enter(Phase::kCompression, in.t);
        touchdown_time_ = in.t;
        ev.touchdown = true;
      }
      break;
    }
    case Phase::kCompression:
      if (elapsed >= cfg_.min_compression_time && in.r_dot >= 0.0) {
        enter(Phase::kExtension, in.t);
        ev.bottom = true;
      }
      break;
    case Phase::kExtension: {
      const bool extended = in.r >= r_touchdown_;
      const bool overdue = in.t - touchdown_time_ > cfg_.max_stance_time;
      if ((elapsed >= cfg_.min_extension_time && extended) || overdue) {
        enter(Phase::kFlight, in.t);
        liftoff_time_ = in.t;
        last_stance_time_ = in.t - touchdown_time_;
        ++hops_;
        ev.liftoff = true;
      }
      break;
    }
  }
  return ev;
}

}  // namespace hopstan
