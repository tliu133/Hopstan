// Kinematics and statics of the two-joint leg and its capstan drive.
#pragma once

#include <Eigen/Core>

#include "hopstan/params.hpp"

namespace hopstan {

using Vec2 = Eigen::Vector2d;
using Mat2 = Eigen::Matrix2d;

// Virtual leg between hip and foot centre. The angle is measured from the
// body's downward axis.
struct PolarLeg {
  double r = 0.0, angle = 0.0;
  double r_dot = 0.0, angle_dot = 0.0;
};

class Leg {
 public:
  explicit Leg(const Params& p);

  // Joint space: q = (hip, knee), knee > 0 folds the shank forward.
  Vec2 foot_position(const Vec2& q) const;  // hip frame aligned with the body
  Mat2 jacobian(const Vec2& q) const;       // d(foot_position)/dq
  PolarLeg polar(const Vec2& q, const Vec2& dq) const;
  Vec2 inverse(double r, double angle) const;
  // Joint speeds for a given (r_dot, angle_dot).
  Vec2 inverse_velocity(const Vec2& q, double r_dot, double angle_dot) const;

  // Joint torques for an axial force (positive pushes the foot away from the
  // hip) and a torque that turns the leg about the hip.
  Vec2 joint_torque(const Vec2& q, double axial_force, double leg_torque) const;
  double axial_force(const Vec2& q, const Vec2& joint_torque) const;

  // Motor <-> joint maps including the hip/knee coupling of the cable.
  Vec2 motor_from_joint(const Vec2& q) const;  // positions and speeds
  Vec2 joint_from_motor(const Vec2& qm) const;
  // Removes the cable stretch caused by the knee motor torque.
  Vec2 joint_from_motor(const Vec2& qm, double knee_motor_torque) const;
  Vec2 motor_torque(const Vec2& joint_torque) const;
  Vec2 joint_torque_from_motor(const Vec2& motor_torque) const;

 private:
  LegParams leg_;
  CapstanParams cap_;
};

}  // namespace hopstan
