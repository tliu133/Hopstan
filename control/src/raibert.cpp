#include "hopstan/raibert.hpp"

#include <algorithm>
#include <cmath>

#include "hopstan/trajectory.hpp"

namespace hopstan {

// ---- height ---------------------------------------------------------------

HeightController::HeightController(const Params& p)
    : cfg_(p.hopper), weight_(p.supported_mass() * kGravity), loss_(p.hopper.energy_loss_init) {}

void HeightController::on_apex(double measured, double target) {
  last_height_ = measured;
  loss_ = std::clamp(loss_ + cfg_.energy_ki * weight_ * (target - measured), 0.0, cfg_.energy_max);
}

double HeightController::thrust(double stroke, double next_target) const {
  const double energy = loss_ + cfg_.energy_kp * weight_ * (next_target - last_height_);
  const double force = std::clamp(energy, 0.0, cfg_.energy_max) / std::max(stroke, 0.02);
  return std::min(force, cfg_.thrust_max);
}

// ---- stance ---------------------------------------------------------------

StanceController::StanceController(const Params& p)
    : cfg_(p.hopper),
      leg_(p),
      r0_(p.leg.r_touchdown),
      damping_(2.0 * p.hopper.damping_ratio * std::sqrt(p.hopper.stiffness * p.supported_mass())),
      friction_(p.friction) {}

StanceOutput StanceController::compute(const Vec2& q, const PolarLeg& leg, const BaseState& base, double thrust,
                                       double pitch_target, double offload) const {
  StanceOutput out;
  out.axial_force = std::max(cfg_.stiffness * (r0_ - leg.r) - damping_ * leg.r_dot + thrust, 0.0);
  // Torque wanted on the body. The leg gets the opposite torque, which the
  // ground returns as a tangential force of leg_torque / r at the foot.
  const double body_torque =
      -cfg_.pitch_kp * (base.pitch - pitch_target) - cfg_.pitch_kd * base.pitch_rate - offload;
  const double limit = cfg_.hip_friction_use * friction_ * out.axial_force * leg.r;
  out.leg_torque = std::clamp(-body_torque, -limit, limit);
  out.joint_torque = leg_.joint_torque(q, out.axial_force, out.leg_torque);
  return out;
}

// ---- swing ----------------------------------------------------------------

namespace {
constexpr double kSwingEnd = 0.75;     // leg angle settled, fraction of the flight
constexpr double kRetractEnd = 0.30;   // shortest leg reached
constexpr double kExtendStart = 0.45;  // leg starts to lengthen again
constexpr double kExtendEnd = 0.80;
}  // namespace

SwingPlanner::SwingPlanner(const Params& p)
    : cfg_(p.hopper), r0_(p.leg.r_touchdown), foot_radius_(p.leg.foot_radius) {}

void SwingPlanner::start(double t, const PolarLeg& leg, const BaseState& base) {
  t0_ = t;
  start_ = leg;
  // Ballistic time until the hip is back at the touchdown height.
  const double drop = std::max(base.z - (r0_ + foot_radius_), 0.0);
  const double vz = base.vz;
  const double disc = std::max(vz * vz + 2.0 * kGravity * drop, 0.0);
  flight_time_ = std::clamp((vz + std::sqrt(disc)) / kGravity, 0.10, 0.60);
}

void SwingPlanner::on_apex(double vx, double vx_target) {
  trim_ = std::clamp(trim_ + cfg_.foot_speed_ki * (vx - vx_target), -cfg_.foot_trim_max, cfg_.foot_trim_max);
}

double SwingPlanner::touchdown_angle(double vx, double vx_target, double stance_time) const {
  const double foot = vx * stance_time / 2.0 + cfg_.foot_speed_gain * (vx - vx_target) + trim_;
  return std::asin(std::clamp(foot, -cfg_.foot_max, cfg_.foot_max) / r0_);
}

PolarLeg SwingPlanner::reference(double t, const BaseState& base, double angle_world) const {
  const double s = (t - t0_) / flight_time_;
  PolarLeg ref;

  const Blend swing = quintic(s / kSwingEnd);
  const double goal = angle_world - base.pitch;
  ref.angle = start_.angle + swing.value * (goal - start_.angle);
  ref.angle_dot = swing.rate / (kSwingEnd * flight_time_) * (goal - start_.angle) - swing.value * base.pitch_rate;

  if (s < kExtendStart) {
    const Blend b = quintic(s / kRetractEnd);
    ref.r = start_.r + b.value * (cfg_.r_retract - start_.r);
    ref.r_dot = b.rate / (kRetractEnd * flight_time_) * (cfg_.r_retract - start_.r);
  } else {
    const double span = kExtendEnd - kExtendStart;
    const Blend b = quintic((s - kExtendStart) / span);
    ref.r = cfg_.r_retract + b.value * (r0_ - cfg_.r_retract);
    ref.r_dot = b.rate / (span * flight_time_) * (r0_ - cfg_.r_retract);
  }
  return ref;
}

}  // namespace hopstan
