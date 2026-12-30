#include "hopstan/controller.hpp"

#include <algorithm>
#include <cmath>

#include "hopstan/trajectory.hpp"

namespace hopstan {
namespace {
constexpr double kHoldTime = 0.5;     // s to reach the touchdown pose
constexpr double kSquatDepth = 0.035;  // m
constexpr double kSquatPeriod = 2.0;   // s
}  // namespace

Controller::Controller(const Params& p, WheelMode wheel, EstimatorKind kind)
    : p_(p),
      leg_(p),
      machine_(p),
      height_(p),
      stance_(p),
      swing_(p),
      wheel_(p, wheel),
      safety_(p) {
  if (kind == EstimatorKind::kUkf) {
    estimator_ = std::make_unique<Ukf>(p);
  } else {
    estimator_ = std::make_unique<Ekf>(p);
  }
}

void Controller::set_behavior(Behavior b) {
  behavior_ = b;
  behavior_start_ = status_.t;
  hold_from_ = status_.leg;
  if (b == Behavior::kHop || b == Behavior::kDrop) machine_.reset(status_.t);
}

void Controller::start(double hip_height, double start_target) {
  start_height_ = hip_height;
  height_cmd_ = start_target;
  speed_cmd_ = 0.0;
}

CommandFrame Controller::impedance(const PolarLeg& ref) const {
  const Vec2 q = leg_.inverse(ref.r, ref.angle);
  const Vec2 dq = leg_.inverse_velocity(q, ref.r_dot, ref.angle_dot);
  const Vec2 qm = leg_.motor_from_joint(q);
  const Vec2 dqm = leg_.motor_from_joint(dq);
  const HopperParams& h = p_.hopper;
  CommandFrame cmd{};
  // The board damps the absolute speed; feed the reference speed forward.
  cmd[kHip] = {DriveMode::kImpedance, h.hip_kd * dqm[0], qm[0], h.hip_kp, h.hip_kd};
  cmd[kKnee] = {DriveMode::kImpedance, h.knee_kd * dqm[1], qm[1], h.knee_kp, h.knee_kd};
  return cmd;
}

CommandFrame Controller::stance_command(const Vec2& q, const BaseState& base, double thrust,
                                        const MotorState& wheel) {
  CommandFrame cmd{};
  cmd[kWheel] = wheel_.stance(wheel);
  const StanceOutput out =
      stance_.compute(q, status_.leg, base, thrust, targets_.pitch, wheel_.body_torque());
  const Vec2 tau = leg_.motor_torque(out.joint_torque);
  const double limit = p_.motor.kt * p_.motor.current_limit;
  for (int i : {kHip, kKnee}) {
    cmd[i].mode = DriveMode::kTorque;
    cmd[i].torque = std::clamp(tau[i], -limit, limit);
  }
  return cmd;
}

CommandFrame Controller::supported(const Vec2& q, const BaseState& base, double rest) {
  const HopperParams& h = p_.hopper;
  const double weight = p_.supported_mass() * kGravity;
  const double damping = 2.0 * 0.4 * std::sqrt(h.stiffness * p_.supported_mass());
  const double axial =
      std::max(weight + h.stiffness * (rest - status_.leg.r) - damping * status_.leg.r_dot, 0.0);
  const double body_torque = -h.pitch_kp * (base.pitch - targets_.pitch) - h.pitch_kd * base.pitch_rate;
  const double cone = h.hip_friction_use * p_.friction * axial * status_.leg.r;
  const Vec2 tau = leg_.motor_torque(leg_.joint_torque(q, axial, std::clamp(-body_torque, -cone, cone)));
  CommandFrame cmd{};
  for (int i : {kHip, kKnee}) cmd[i] = {DriveMode::kTorque, tau[i], 0.0, 0.0, 0.0};
  return cmd;
}

void Controller::track_apex(const BaseState& base) {
  if (falling_ || base.vz > 0.0) return;
  falling_ = true;
  if (machine_.hops() == 0) return;  // the initial drop is not a hop
  status_.last_apex = base.z - (p_.leg.r_touchdown + p_.leg.foot_radius);
  height_.on_apex(status_.last_apex, height_cmd_);
  swing_.on_apex(base.vx, speed_cmd_);
  height_cmd_ += std::clamp(targets_.height - height_cmd_, -p_.hopper.height_step, p_.hopper.height_step);
  speed_cmd_ += std::clamp(targets_.speed - speed_cmd_, -p_.hopper.speed_step, p_.hopper.speed_step);
}

CommandFrame Controller::update(const SensorFrame& frame) {
  const double dt = primed_ ? std::clamp(frame.t - last_t_, 0.0, 0.01) : p_.dt;
  last_t_ = frame.t;
  status_.t = frame.t;

  // Joint state from the motor encoders, corrected for the cable stretch.
  const Vec2 qm(frame.motor[kHip].pos, frame.motor[kKnee].pos);
  const Vec2 dqm(frame.motor[kHip].vel, frame.motor[kKnee].vel);
  const Vec2 tau_meas(p_.motor.kt * frame.motor[kHip].current, p_.motor.kt * frame.motor[kKnee].current);
  const Vec2 q = leg_.joint_from_motor(qm, tau_meas[1]);
  const Vec2 dq = leg_.joint_from_motor(dqm);
  status_.leg = leg_.polar(q, dq);
  status_.axial_force = leg_.axial_force(q, leg_.joint_torque_from_motor(tau_meas));

  const LegMeasurement leg_meas{leg_.foot_position(q), leg_.jacobian(q) * dq, dq[0] + dq[1]};

  if (!primed_) {
    primed_ = true;
    StateVec mean = StateVec::Zero(), sd;
    // Held still: the accelerometer shows gravity only.
    mean << start_height_, 0.0, 0.0, std::atan2(frame.imu.ax, frame.imu.az), 0.0;
    sd << 0.02, 0.02, 0.02, 0.02, 0.02;
    estimator_->reset(mean, sd);
    hold_from_ = status_.leg;
  }
  if (behavior_ == Behavior::kHold) {
    // Someone holds the robot: average the gyro bias and the tilt.
    StateVec x = estimator_->state(), sd;
    const double a = dt / 0.2;
    x << start_height_, 0.0, 0.0, x[3] + a * (std::atan2(frame.imu.ax, frame.imu.az) - x[3]),
        x[4] + a * (frame.imu.gyro - x[4]);
    sd << 0.005, 0.02, 0.02, 0.01, 0.003;
    estimator_->reset(x, sd);
  }
  estimator_->predict(frame.imu, dt);

  const bool supported_mode = behavior_ == Behavior::kStand || behavior_ == Behavior::kSquat;
  if (supported_mode) {
    estimator_->correct(leg_meas, frame.t - behavior_start_);
  } else if (machine_.in_stance()) {
    estimator_->correct(leg_meas, frame.t - machine_.touchdown_time());
  }
  BaseState base = has_external_ ? external_ : estimator_->base();

  CommandFrame cmd{};
  switch (behavior_) {
    case Behavior::kHold: {
      const Blend b = quintic((frame.t - behavior_start_) / kHoldTime);
      PolarLeg ref;
      ref.r = hold_from_.r + b.value * (p_.leg.r_touchdown - hold_from_.r);
      ref.angle = hold_from_.angle * (1.0 - b.value);
      cmd = impedance(ref);
      break;
    }
    case Behavior::kStand:
      cmd = supported(q, base, p_.leg.r_touchdown);
      break;
    case Behavior::kSquat: {
      const double phase = 2.0 * M_PI * (frame.t - behavior_start_) / kSquatPeriod;
      cmd = supported(q, base, p_.leg.r_touchdown - 0.5 * kSquatDepth * (1.0 - std::cos(phase)));
      break;
    }
    case Behavior::kDrop:
    case Behavior::kHop: {
      const bool hop = behavior_ == Behavior::kHop;
      PolarLeg ref;
      ref.r = p_.leg.r_touchdown;
      const double angle =
          hop ? swing_.touchdown_angle(base.vx, speed_cmd_, machine_.last_stance_time()) : 0.0;
      const bool planned = hop && machine_.hops() > 0;
      if (planned) {
        ref = swing_.reference(frame.t, base, angle);
      } else {
        ref.angle = angle - base.pitch;
        ref.angle_dot = -base.pitch_rate;
      }

      const PhaseEvents ev = machine_.update({frame.t, status_.leg.r, status_.leg.r_dot, ref.r,
                                              status_.axial_force, base.vz});
      if (ev.touchdown) thrust_ = 0.0;
      if (ev.bottom && hop) {
        thrust_ = height_.thrust(p_.leg.r_touchdown - status_.leg.r, height_cmd_);
      }
      if (ev.liftoff) {
        falling_ = false;
        swing_.start(frame.t, status_.leg, base);
        if (hop) ref = swing_.reference(frame.t, base, angle);
      }

      if (machine_.in_stance()) {
        cmd = stance_command(q, base, thrust_, frame.motor[kWheel]);
      } else {
        track_apex(base);
        cmd = impedance(ref);
        // Torque of the leg drive on the body, opposite to what it applies to
        // the leg. The measured current includes the board's impedance loop.
        const double hip_reaction = -(tau_meas[0] + tau_meas[1]);
        cmd[kWheel] = wheel_.flight(base, targets_.pitch, hip_reaction, frame.motor[kWheel]);
      }
      break;
    }
  }

  if (safety_.check(frame, status_.leg, base.pitch, dt) != Trip::kNone) cmd = safety_.damping_command();

  status_.phase = machine_.phase();
  status_.hops = machine_.hops();
  status_.estimate = base;
  status_.thrust = thrust_;
  status_.height_target = height_cmd_;
  status_.speed_target = speed_cmd_;
  status_.loss_estimate = height_.loss_estimate();
  status_.trip = safety_.tripped();
  last_command_ = cmd;
  return cmd;
}

}  // namespace hopstan
