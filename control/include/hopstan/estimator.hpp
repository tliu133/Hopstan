// Fusion of the IMU with the leg kinematics.
//
// State: hip height, horizontal speed, vertical speed, pitch, gyro bias.
// The IMU drives the prediction every cycle. While the foot is on the ground
// the leg kinematics give three constraints: the hip height above the foot and
// the two components of the hip velocity. They are written as residuals
//     h(x) = state - kinematics(joints, pitch, gyro - bias) = 0
// because the kinematics themselves depend on the pitch and the bias.
#pragma once

#include <Eigen/Core>

#include "hopstan/leg.hpp"
#include "hopstan/params.hpp"
#include "hopstan/types.hpp"

namespace hopstan {

using StateVec = Eigen::Matrix<double, 5, 1>;
using StateMat = Eigen::Matrix<double, 5, 5>;
using MeasVec = Eigen::Matrix<double, 3, 1>;
using MeasMat = Eigen::Matrix<double, 3, 3>;

// Leg measurement of one cycle, body frame.
struct LegMeasurement {
  Vec2 foot;            // foot centre relative to the hip
  Vec2 foot_velocity;   // same, from the joint speeds
  double shank_rate;    // joint speed sum: shank rotation relative to the body
};

class Estimator {
 public:
  explicit Estimator(const Params& p);
  virtual ~Estimator() = default;

  void reset(const StateVec& mean, const StateVec& std_dev);
  void predict(const ImuSample& imu, double dt);
  void correct(const LegMeasurement& leg, double time_since_touchdown);

  BaseState base() const;
  const StateVec& state() const { return x_; }
  const StateMat& covariance() const { return p_; }

 protected:
  virtual void do_predict(const ImuSample& imu, double dt) = 0;
  virtual void do_correct(const LegMeasurement& leg, const MeasMat& noise) = 0;

  StateVec process(const StateVec& x, const ImuSample& imu, double dt) const;
  MeasVec residual(const StateVec& x, const LegMeasurement& leg) const;
  StateMat process_noise(double dt) const;

  EstimatorParams cfg_;
  double foot_radius_;
  StateVec x_ = StateVec::Zero();
  StateMat p_ = StateMat::Identity();
  double gyro_ = 0.0;  // last raw reading
};

// Unscented filter with 11 sigma points; no derivatives needed.
class Ukf : public Estimator {
 public:
  explicit Ukf(const Params& p);

 private:
  using Sigma = Eigen::Matrix<double, 5, 11>;
  Sigma sigma_points() const;
  void do_predict(const ImuSample& imu, double dt) override;
  void do_correct(const LegMeasurement& leg, const MeasMat& noise) override;

  double lambda_, wm0_, wc0_, wi_;
};

// Extended filter with hand-derived Jacobians, for comparison.
class Ekf : public Estimator {
 public:
  using Estimator::Estimator;

 private:
  void do_predict(const ImuSample& imu, double dt) override;
  void do_correct(const LegMeasurement& leg, const MeasMat& noise) override;
};

}  // namespace hopstan
