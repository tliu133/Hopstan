// Hopping phases and the conditions that switch between them.
#pragma once

#include "hopstan/params.hpp"

namespace hopstan {

enum class Phase { kFlight = 0, kCompression = 1, kExtension = 2 };

struct PhaseInput {
  double t = 0.0;
  double r = 0.0;            // measured leg length
  double r_dot = 0.0;
  double r_command = 0.0;    // commanded leg length in flight
  double axial_force = 0.0;  // from the motor currents
  double vz = 0.0;           // estimated vertical speed
};

struct PhaseEvents {
  bool touchdown = false, bottom = false, liftoff = false;
};

class HopStateMachine {
 public:
  explicit HopStateMachine(const Params& p);
  void reset(double t);
  PhaseEvents update(const PhaseInput& in);

  Phase phase() const { return phase_; }
  bool in_stance() const { return phase_ != Phase::kFlight; }
  double phase_start() const { return phase_start_; }
  double touchdown_time() const { return touchdown_time_; }
  double liftoff_time() const { return liftoff_time_; }
  double last_stance_time() const { return last_stance_time_; }
  int hops() const { return hops_; }

 private:
  void enter(Phase next, double t);

  HopperParams cfg_;
  double r_touchdown_;
  Phase phase_ = Phase::kFlight;
  double phase_start_ = 0.0, touchdown_time_ = 0.0, liftoff_time_ = 0.0;
  double last_stance_time_;
  int hops_ = 0;
};

}  // namespace hopstan
