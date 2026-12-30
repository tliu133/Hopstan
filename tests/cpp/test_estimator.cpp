#include <Eigen/Eigenvalues>
#include <cmath>
#include <memory>
#include <random>

#include "common.hpp"
#include "hopstan/estimator.hpp"

using namespace hopstan;

namespace {

constexpr double kDt = 0.001;

// Known planar motion; the IMU and leg readings follow from it.
struct Motion {
  double pitch0 = 0.05, amp = 0.08, w = 9.0;
  double pitch(double t) const { return pitch0 + amp * std::sin(w * t); }
  double rate(double t) const { return amp * w * std::cos(w * t); }
  double x(double t) const { return 0.2 * t + 0.01 * std::sin(7.0 * t); }
  double vx(double t) const { return 0.2 + 0.07 * std::cos(7.0 * t); }
  double ax(double t) const { return -0.49 * std::sin(7.0 * t); }
  double z(double t) const { return 0.16 + 0.015 * std::cos(20.0 * t); }
  double vz(double t) const { return -0.3 * std::sin(20.0 * t); }
  double az(double t) const { return -6.0 * std::cos(20.0 * t); }
};

Vec2 to_body(const Vec2& v, double pitch) {
  return {std::cos(pitch) * v[0] + std::sin(pitch) * v[1], -std::sin(pitch) * v[0] + std::cos(pitch) * v[1]};
}

ImuSample imu_at(const Motion& m, double t, double bias) {
  const Vec2 f = to_body({m.ax(t), m.az(t) + kGravity}, m.pitch(t));
  ImuSample s;
  s.ax = f[0];
  s.az = f[1];
  s.gyro = m.rate(t) + bias;
  return s;
}

// Foot centre fixed at x_foot, height foot_radius; the shank does not turn in
// the world so that the foot does not roll.
LegMeasurement leg_at(const Motion& m, double t, double x_foot, double radius) {
  LegMeasurement l;
  const Vec2 world(x_foot - m.x(t), radius - m.z(t));
  l.foot = to_body(world, m.pitch(t));
  const Vec2 rel = to_body({-m.vx(t), -m.vz(t)}, m.pitch(t));
  l.foot_velocity = rel - m.rate(t) * Vec2(-l.foot[1], l.foot[0]);
  l.shank_rate = -m.rate(t);
  return l;
}

}  // namespace

template <typename T>
std::unique_ptr<Estimator> make(const Params& p) {
  return std::make_unique<T>(p);
}

template <typename T>
class Filter : public ::testing::Test {};
using Filters = ::testing::Types<Ukf, Ekf>;
TYPED_TEST_SUITE(Filter, Filters);

TYPED_TEST(Filter, FollowsAStanceWithWrongStartAndGyroBias) {
  const Params p = nominal();
  auto f = make<TypeParam>(p);
  const Motion m;
  std::mt19937 rng(3);
  std::normal_distribution<double> n;
  StateVec mean, sd;
  mean << m.z(0) + 0.01, 0.0, 0.0, m.pitch(0) + 0.04, 0.0;
  sd << 0.02, 0.3, 0.3, 0.05, 0.05;
  f->reset(mean, sd);
  const double bias = 0.03;
  for (int k = 1; k <= 3000; ++k) {
    const double t = k * kDt;
    ImuSample s = imu_at(m, t - 0.5 * kDt, bias);
    s.gyro += 0.005 * n(rng);
    s.ax += 0.05 * n(rng);
    s.az += 0.05 * n(rng);
    f->predict(s, kDt);
    f->correct(leg_at(m, t, 0.0, p.leg.foot_radius), t);
  }
  const double t = 3.0;
  EXPECT_NEAR(f->base().z, m.z(t), 0.002);
  EXPECT_NEAR(f->base().vx, m.vx(t), 0.05);
  EXPECT_NEAR(f->base().vz, m.vz(t), 0.05);
  EXPECT_NEAR(f->base().pitch, m.pitch(t), 0.015);
  EXPECT_NEAR(f->state()[4], bias, 0.01);
}

TYPED_TEST(Filter, FlightIsBallisticAndTheUncertaintyGrows) {
  const Params p = nominal();
  auto f = make<TypeParam>(p);
  StateVec mean, sd;
  mean << 0.18, 0.3, 1.5, 0.0, 0.0;
  sd << 0.002, 0.02, 0.02, 0.01, 0.001;
  f->reset(mean, sd);
  const double before = f->covariance()(0, 0);
  for (int k = 0; k < 200; ++k) f->predict(ImuSample{}, kDt);  // free fall: no specific force
  EXPECT_NEAR(f->base().z, 0.18 + 1.5 * 0.2 - 0.5 * kGravity * 0.04, 1e-6);
  EXPECT_NEAR(f->base().vz, 1.5 - kGravity * 0.2, 1e-6);
  EXPECT_NEAR(f->base().vx, 0.3, 1e-6);
  EXPECT_GT(f->covariance()(0, 0), before);
}

TYPED_TEST(Filter, CovarianceStaysSymmetricAndPositive) {
  const Params p = nominal();
  auto f = make<TypeParam>(p);
  const Motion m;
  StateVec mean, sd;
  mean << m.z(0), m.vx(0), 0.0, m.pitch(0), 0.0;
  sd << 0.02, 0.3, 0.3, 0.05, 0.05;
  f->reset(mean, sd);
  for (int k = 1; k <= 20000; ++k) {
    const double t = k * kDt;
    f->predict(imu_at(m, t, 0.0), kDt);
    if (k % 500 < 120) f->correct(leg_at(m, t, 0.2 * t, p.leg.foot_radius), 0.05);
  }
  const StateMat c = f->covariance();
  EXPECT_LT((c - c.transpose()).norm(), 1e-9);
  EXPECT_GT(Eigen::SelfAdjointEigenSolver<StateMat>(c).eigenvalues().minCoeff(), 0.0);
}
