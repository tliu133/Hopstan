#include "hopstan/leg.hpp"

#include <algorithm>
#include <cmath>

namespace hopstan {

Leg::Leg(const Params& p) : leg_(p.leg), cap_(p.capstan) {}

Vec2 Leg::foot_position(const Vec2& q) const {
  const double a = q[0], b = q[0] + q[1];
  return {leg_.l_thigh * std::sin(a) + leg_.l_shank * std::sin(b),
          -leg_.l_thigh * std::cos(a) - leg_.l_shank * std::cos(b)};
}

Mat2 Leg::jacobian(const Vec2& q) const {
  const double a = q[0], b = q[0] + q[1];
  Mat2 j;
  j(0, 1) = leg_.l_shank * std::cos(b);
  j(1, 1) = leg_.l_shank * std::sin(b);
  j(0, 0) = leg_.l_thigh * std::cos(a) + j(0, 1);
  j(1, 0) = leg_.l_thigh * std::sin(a) + j(1, 1);
  return j;
}

PolarLeg Leg::polar(const Vec2& q, const Vec2& dq) const {
  const Vec2 p = foot_position(q);
  const Vec2 v = jacobian(q) * dq;
  PolarLeg out;
  out.r = std::max(p.norm(), 1e-6);
  out.angle = std::atan2(p[0], -p[1]);
  const Vec2 radial = p / out.r;
  const Vec2 tangential(-radial[1], radial[0]);  // direction of increasing angle
  out.r_dot = radial.dot(v);
  out.angle_dot = tangential.dot(v) / out.r;
  return out;
}

Vec2 Leg::inverse(double r, double angle) const {
  const double a = leg_.l_thigh, b = leg_.l_shank;
  const double rc = std::clamp(r, leg_.r_min, leg_.r_max);
  const double knee = std::acos(std::clamp((rc * rc - a * a - b * b) / (2 * a * b), -1.0, 1.0));
  const double lead = std::atan2(b * std::sin(knee), a + b * std::cos(knee));
  return {angle - lead, knee};
}

Vec2 Leg::inverse_velocity(const Vec2& q, double r_dot, double angle_dot) const {
  const Vec2 p = foot_position(q);
  const double r = std::max(p.norm(), 1e-6);
  const Vec2 radial = p / r;
  const Vec2 v = radial * r_dot + Vec2(-radial[1], radial[0]) * r * angle_dot;
  const Mat2 j = jacobian(q);
  const double det = j(0, 0) * j(1, 1) - j(0, 1) * j(1, 0);
  if (std::abs(det) < 1e-5) return Vec2::Zero();
  return Vec2(j(1, 1) * v[0] - j(0, 1) * v[1], -j(1, 0) * v[0] + j(0, 0) * v[1]) / det;
}

Vec2 Leg::joint_torque(const Vec2& q, double axial_force, double leg_torque) const {
  const Vec2 p = foot_position(q);
  const double r = std::max(p.norm(), 1e-6);
  const Vec2 radial = p / r;
  const Vec2 force = radial * axial_force + Vec2(-radial[1], radial[0]) * (leg_torque / r);
  return jacobian(q).transpose() * force;
}

double Leg::axial_force(const Vec2& q, const Vec2& tau) const {
  const Vec2 p = foot_position(q);
  const Mat2 jt = jacobian(q).transpose();
  const double det = jt(0, 0) * jt(1, 1) - jt(0, 1) * jt(1, 0);
  if (std::abs(det) < 1e-5) return 0.0;
  const Vec2 f = Vec2(jt(1, 1) * tau[0] - jt(0, 1) * tau[1], -jt(1, 0) * tau[0] + jt(0, 0) * tau[1]) / det;
  return f.dot(p) / p.norm();
}

Vec2 Leg::motor_from_joint(const Vec2& q) const {
  return {q[0], cap_.ratio * q[1] + cap_.cable_sign * q[0]};
}

Vec2 Leg::joint_from_motor(const Vec2& qm) const {
  return {qm[0], (qm[1] - cap_.cable_sign * qm[0]) / cap_.ratio};
}

Vec2 Leg::joint_from_motor(const Vec2& qm, double knee_motor_torque) const {
  return joint_from_motor(Vec2(qm[0], qm[1] - knee_motor_torque / cap_.stiffness));
}

Vec2 Leg::motor_torque(const Vec2& tau) const {
  const double knee = tau[1] / cap_.ratio;
  return {tau[0] - cap_.cable_sign * knee, knee};
}

Vec2 Leg::joint_torque_from_motor(const Vec2& taum) const {
  return {taum[0] + cap_.cable_sign * taum[1], cap_.ratio * taum[1]};
}

}  // namespace hopstan
