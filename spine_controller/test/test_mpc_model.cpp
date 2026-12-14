// Contracts for the pure MPC model library (no ROS).
#include <gtest/gtest.h>

#include <cmath>

#include <Eigen/Geometry>

#include "spine_controller/mpc_model.hpp"

namespace mm = spine_controller::mpc_model;

namespace {
Eigen::Quaterniond rotZ(double deg) {
  return Eigen::Quaterniond(Eigen::AngleAxisd(deg * M_PI / 180.0, Eigen::Vector3d::UnitZ()));
}
}  // namespace

TEST(OrientationError, ZeroWhenEqual) {
  const Eigen::Quaterniond q(Eigen::AngleAxisd(0.7, Eigen::Vector3d(1, 2, 3).normalized()));
  EXPECT_LT(mm::orientationError(q, q).norm(), 1e-12);
}

TEST(OrientationError, NinetyAboutZ) {
  const Eigen::Vector3d e = mm::orientationError(rotZ(90.0), Eigen::Quaterniond::Identity());
  EXPECT_NEAR(e.x(), 0.0, 1e-9);
  EXPECT_NEAR(e.y(), 0.0, 1e-9);
  EXPECT_NEAR(e.z(), M_PI / 2.0, 1e-9);
}

TEST(OrientationError, ShortestPathAcrossPi) {
  const Eigen::Vector3d e = mm::orientationError(rotZ(170.0), rotZ(-170.0));
  EXPECT_NEAR(e.norm(), 20.0 * M_PI / 180.0, 1e-9);
}

TEST(OrientationError, QuaternionSignDoesNotMatter) {
  const Eigen::Quaterniond current = rotZ(30.0);
  const Eigen::Quaterniond target(Eigen::AngleAxisd(0.4, Eigen::Vector3d::UnitX()));
  const Eigen::Quaterniond flipped(-target.w(), -target.x(), -target.y(), -target.z());
  EXPECT_LT((mm::orientationError(current, target) - mm::orientationError(current, flipped)).norm(), 1e-12);
}

TEST(BuildModel, Shapes) {
  Eigen::MatrixXd A, B;
  const double dt = 0.01, tau = 0.05;
  mm::buildModel(dt, tau, 1.0, A, B);
  ASSERT_EQ(A.rows(), 12);
  ASSERT_EQ(A.cols(), 12);
  ASSERT_EQ(B.rows(), 12);
  ASSERT_EQ(B.cols(), 6);
  EXPECT_DOUBLE_EQ(A(0, 6), dt);
  EXPECT_DOUBLE_EQ(A(3, 9), dt);
  EXPECT_DOUBLE_EQ(A(6, 6), 1.0 - dt / tau);
  EXPECT_DOUBLE_EQ(B(6, 0), dt / tau);
  EXPECT_DOUBLE_EQ(B(0, 0), 0.0);
}

// A held command settles at gain * command: the arm reaches only a fraction of each Servo twist.
TEST(BuildModel, HeldCommandSettlesAtGainTimesCommand) {
  Eigen::MatrixXd A, B;
  const double dt = 0.01, tau = 0.085, gain = 0.12;
  mm::buildModel(dt, tau, gain, A, B);
  Eigen::VectorXd u(6);
  u << 0.02, -0.01, 0.03, 0.1, -0.2, 0.05;
  Eigen::VectorXd x = Eigen::VectorXd::Zero(12);
  for (int k = 0; k < 2000; ++k) x = A * x + B * u;  // 20 s, many time constants
  EXPECT_LT((x.tail<6>() - gain * u).norm(), 1e-9);
}

TEST(HoldReference, ZeroFeedForwardIsConstant) {
  const Eigen::Vector3d p(0.1, -0.2, 0.3);
  const Eigen::MatrixXd R = mm::holdReference(p, Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero(), 15, 0.01);
  ASSERT_EQ(R.rows(), 12);
  ASSERT_EQ(R.cols(), 15);
  Eigen::VectorXd expected = Eigen::VectorXd::Zero(12);
  expected.head<3>() = p;
  for (int i = 0; i < 15; ++i) {
    EXPECT_LT((R.col(i) - expected).norm(), 1e-15) << "column " << i;
  }
}

TEST(StateVector, OrientationIsTheErrorToTarget) {
  const Eigen::VectorXd x = mm::stateVector(Eigen::Vector3d(1, 2, 3), rotZ(10.0), rotZ(0.0),
                                            Eigen::Vector3d(4, 5, 6), Eigen::Vector3d(7, 8, 9));
  ASSERT_EQ(x.size(), 12);
  EXPECT_DOUBLE_EQ(x(0), 1.0);
  EXPECT_NEAR(x(5), 10.0 * M_PI / 180.0, 1e-9);
  EXPECT_DOUBLE_EQ(x(6), 4.0);
  EXPECT_DOUBLE_EQ(x(11), 9.0);
}
