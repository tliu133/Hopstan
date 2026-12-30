#include "hopstan/estimator.hpp"

#include <Eigen/Cholesky>
#include <Eigen/LU>
#include <cmath>

namespace hopstan {
namespace {

enum { kZ = 0, kVx = 1, kVz = 2, kPitch = 3, kBias = 4 };

// Counter-clockwise rotation, body to world.
Vec2 rotate(const Vec2& v, double angle) {
  const double c = std::cos(angle), s = std::sin(angle);
  return {c * v[0] - s * v[1], s * v[0] + c * v[1]};
}

Vec2 perp(const Vec2& v) { return {-v[1], v[0]}; }  // d(rotate)/d(angle)

}  // namespace

Estimator::Estimator(const Params& p) : cfg_(p.estimator), foot_radius_(p.leg.foot_radius) {}

void Estimator::reset(const StateVec& mean, const StateVec& std_dev) {
  x_ = mean;
  p_ = std_dev.array().square().matrix().asDiagonal();
}

BaseState Estimator::base() const {
  return {x_[kZ], x_[kVx], x_[kVz], x_[kPitch], gyro_ - x_[kBias]};
}

StateVec Estimator::process(const StateVec& x, const ImuSample& imu, double dt) const {
  StateVec n = x;
  const double rate = imu.gyro - x[kBias];
  // Rotate with the pitch at the middle of the interval.
  const Vec2 a = rotate(Vec2(imu.ax, imu.az), x[kPitch] + 0.5 * rate * dt);
  const double az = a[1] - kGravity;
  n[kZ] += x[kVz] * dt + 0.5 * az * dt * dt;
  n[kVx] += a[0] * dt;
  n[kVz] += az * dt;
  n[kPitch] += rate * dt;
  return n;
}

MeasVec Estimator::residual(const StateVec& x, const LegMeasurement& leg) const {
  const double rate = gyro_ - x[kBias];
  const Vec2 foot = rotate(leg.foot, x[kPitch]);
  // Velocity of the foot centre relative to the hip, world frame.
  const Vec2 rel = rotate(leg.foot_velocity + rate * perp(leg.foot), x[kPitch]);
  // The spherical foot rolls without slipping: its centre moves at -w*R.
  const double roll = -(rate + leg.shank_rate) * foot_radius_;
  return {x[kZ] - (foot_radius_ - foot[1]), x[kVx] - (roll - rel[0]), x[kVz] + rel[1]};
}

StateMat Estimator::process_noise(double dt) const {
  StateVec q;
  q << cfg_.q_z, cfg_.q_v, cfg_.q_v, cfg_.q_pitch, cfg_.q_bias;
  return (q.array().square() * dt).matrix().asDiagonal();
}

void Estimator::predict(const ImuSample& imu, double dt) {
  gyro_ = imu.gyro;
  do_predict(imu, dt);
}

void Estimator::correct(const LegMeasurement& leg, double since_touchdown) {
  // The impact and a possible slip spoil the first milliseconds.
  const double fade = std::exp(-since_touchdown / cfg_.touchdown_settle);
  const double scale = 1.0 + (cfg_.touchdown_inflation - 1.0) * fade;
  MeasVec r(cfg_.r_z, cfg_.r_v, cfg_.r_v);
  r *= scale;
  do_correct(leg, MeasMat(r.array().square().matrix().asDiagonal()));
}

// ---- unscented -------------------------------------------------------------

Ukf::Ukf(const Params& p) : Estimator(p) {
  constexpr double n = 5.0, alpha = 1.0, beta = 2.0, kappa = 0.0;
  lambda_ = alpha * alpha * (n + kappa) - n;
  wm0_ = lambda_ / (n + lambda_);
  wc0_ = wm0_ + 1.0 - alpha * alpha + beta;
  wi_ = 0.5 / (n + lambda_);
}

Ukf::Sigma Ukf::sigma_points() const {
  const StateMat scaled = (5.0 + lambda_) * p_;
  const StateMat root = scaled.llt().matrixL();
  Sigma s;
  s.col(0) = x_;
  for (int i = 0; i < 5; ++i) {
    s.col(1 + i) = x_ + root.col(i);
    s.col(6 + i) = x_ - root.col(i);
  }
  return s;
}

void Ukf::do_predict(const ImuSample& imu, double dt) {
  Sigma s = sigma_points();
  for (int i = 0; i < 11; ++i) s.col(i) = process(s.col(i), imu, dt);
  x_ = wm0_ * s.col(0) + wi_ * s.rightCols<10>().rowwise().sum();
  p_ = process_noise(dt);
  for (int i = 0; i < 11; ++i) {
    const StateVec d = s.col(i) - x_;
    p_ += (i == 0 ? wc0_ : wi_) * d * d.transpose();
  }
}

void Ukf::do_correct(const LegMeasurement& leg, const MeasMat& noise) {
  const Sigma s = sigma_points();
  Eigen::Matrix<double, 3, 11> z;
  for (int i = 0; i < 11; ++i) z.col(i) = residual(s.col(i), leg);
  const MeasVec mean = wm0_ * z.col(0) + wi_ * z.rightCols<10>().rowwise().sum();
  MeasMat pzz = noise;
  Eigen::Matrix<double, 5, 3> pxz = Eigen::Matrix<double, 5, 3>::Zero();
  for (int i = 0; i < 11; ++i) {
    const double w = i == 0 ? wc0_ : wi_;
    const MeasVec dz = z.col(i) - mean;
    pzz += w * dz * dz.transpose();
    pxz += w * (s.col(i) - x_) * dz.transpose();
  }
  const Eigen::Matrix<double, 5, 3> k = pxz * pzz.inverse();
  x_ -= k * mean;  // the residual should be zero
  p_ -= k * pzz * k.transpose();
  p_ = 0.5 * (p_ + p_.transpose()).eval();
}

// ---- extended --------------------------------------------------------------

void Ekf::do_predict(const ImuSample& imu, double dt) {
  const double mid = x_[kPitch] + 0.5 * (imu.gyro - x_[kBias]) * dt;
  const Vec2 da = perp(rotate(Vec2(imu.ax, imu.az), mid));
  StateMat f = StateMat::Identity();
  f(kZ, kVz) = dt;
  f(kZ, kPitch) = 0.5 * da[1] * dt * dt;
  f(kZ, kBias) = -0.25 * da[1] * dt * dt * dt;
  f(kVx, kPitch) = da[0] * dt;
  f(kVx, kBias) = -0.5 * da[0] * dt * dt;
  f(kVz, kPitch) = da[1] * dt;
  f(kVz, kBias) = -0.5 * da[1] * dt * dt;
  f(kPitch, kBias) = -dt;
  x_ = process(x_, imu, dt);
  p_ = f * p_ * f.transpose() + process_noise(dt);
}

void Ekf::do_correct(const LegMeasurement& leg, const MeasMat& noise) {
  const double rate = gyro_ - x_[kBias];
  const Vec2 dfoot = perp(rotate(leg.foot, x_[kPitch]));
  const Vec2 drel = perp(rotate(leg.foot_velocity + rate * perp(leg.foot), x_[kPitch]));
  Eigen::Matrix<double, 3, 5> h = Eigen::Matrix<double, 3, 5>::Zero();
  h(0, kZ) = 1.0;
  h(0, kPitch) = dfoot[1];
  h(1, kVx) = 1.0;
  h(1, kPitch) = drel[0];
  h(1, kBias) = -dfoot[0] - foot_radius_;
  h(2, kVz) = 1.0;
  h(2, kPitch) = drel[1];
  h(2, kBias) = -dfoot[1];
  const MeasMat s = h * p_ * h.transpose() + noise;
  const Eigen::Matrix<double, 5, 3> k = p_ * h.transpose() * s.inverse();
  x_ -= k * residual(x_, leg);
  const StateMat i_kh = StateMat::Identity() - k * h;
  p_ = i_kh * p_ * i_kh.transpose() + k * noise * k.transpose();
}

}  // namespace hopstan
