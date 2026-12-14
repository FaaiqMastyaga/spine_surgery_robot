// Contracts for spine_camera_lock/lock_check.hpp: the residual and the lock state machine.
#include <gtest/gtest.h>

#include <cmath>

#include "spine_camera_lock/lock_check.hpp"

using spine_camera_lock::LockCheck;
using spine_camera_lock::LockResidual;
using spine_camera_lock::LockState;
using spine_camera_lock::lock_residual;

namespace {

const LockResidual kGood{1.0, 0.5};
const LockResidual kBad{4.0, 0.0};

Eigen::Isometry3d some_pose() {
  Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
  T.linear() = Eigen::AngleAxisd(0.3, Eigen::Vector3d(1, 2, 3).normalized()).toRotationMatrix();
  T.translation() = Eigen::Vector3d(0.4, -0.2, 0.9);
  return T;
}

LockCheck locked_at(double t) {
  LockCheck check;
  check.on_locked(t);
  return check;
}

}  // namespace

TEST(Residual, IdentityIsZero) {
  const auto r = lock_residual(some_pose(), some_pose());
  EXPECT_NEAR(r.position_mm, 0.0, 1e-9);
  EXPECT_NEAR(r.angle_deg, 0.0, 1e-6);
}

TEST(Residual, Translation) {
  Eigen::Isometry3d measured = some_pose();
  measured.translation() += Eigen::Vector3d(0.003, 0.004, 0.0);
  const auto r = lock_residual(some_pose(), measured);
  EXPECT_NEAR(r.position_mm, 5.0, 1e-9);
  EXPECT_NEAR(r.angle_deg, 0.0, 1e-6);
}

TEST(Residual, Rotation) {
  Eigen::Isometry3d measured = some_pose();
  measured.linear() = measured.linear() * Eigen::AngleAxisd(2.0 * M_PI / 180.0, Eigen::Vector3d::UnitZ());
  const auto r = lock_residual(some_pose(), measured);
  EXPECT_NEAR(r.position_mm, 0.0, 1e-9);
  EXPECT_NEAR(r.angle_deg, 2.0, 1e-9);
}

TEST(LockCheck, StartsLockingThenOk) {
  LockCheck check;
  EXPECT_EQ(check.state(0.0), LockState::Locking);
  check.on_locked(10.0);
  EXPECT_EQ(check.state(10.0), LockState::Ok);
}

TEST(LockCheck, SamplesIgnoredWhileLocking) {
  LockCheck check;
  check.on_sample(0.0, kBad);
  check.on_sample(1.0, kBad);
  EXPECT_EQ(check.state(1.0), LockState::Locking);
  EXPECT_FALSE(check.last().has_value());
  check.on_locked(1.0);
  EXPECT_EQ(check.state(1.0), LockState::Ok);
}

TEST(LockCheck, UnverifiedWithoutSamples) {
  LockCheck check = locked_at(0.0);
  EXPECT_EQ(check.state(0.5), LockState::Ok);
  EXPECT_EQ(check.state(0.51), LockState::Unverified);
  check.on_sample(1.0, kGood);
  EXPECT_EQ(check.state(1.0), LockState::Ok);
}

TEST(LockCheck, StaleOnlyAfterContinuousExceed) {
  LockCheck check = locked_at(0.0);
  check.on_sample(1.0, kBad);
  check.on_sample(1.25, kBad);
  EXPECT_EQ(check.state(1.25), LockState::Ok);
  check.on_sample(1.5, kBad);
  EXPECT_EQ(check.state(1.5), LockState::Stale);
}

TEST(LockCheck, GoodSampleResetsExceedTimer) {
  LockCheck check = locked_at(0.0);
  check.on_sample(1.0, kBad);
  check.on_sample(1.3, kGood);
  check.on_sample(1.4, kBad);
  check.on_sample(1.6, kBad);
  EXPECT_EQ(check.state(1.6), LockState::Ok);
  check.on_sample(1.9, kBad);
  EXPECT_EQ(check.state(1.9), LockState::Stale);
}

TEST(LockCheck, AtLimitIsNotExceeding) {
  LockCheck check = locked_at(0.0);
  for (int i = 0; i <= 10; ++i) {
    check.on_sample(0.1 * i, LockResidual{3.0, 1.5});
  }
  EXPECT_EQ(check.state(1.0), LockState::Ok);
}

TEST(LockCheck, AngleAloneGoesStale) {
  LockCheck check = locked_at(0.0);
  check.on_sample(1.0, LockResidual{0.5, 2.0});
  check.on_sample(1.25, LockResidual{0.5, 2.0});
  check.on_sample(1.5, LockResidual{0.5, 2.0});
  EXPECT_EQ(check.state(1.5), LockState::Stale);
}

TEST(LockCheck, GapWhileExceedingKeepsTimer) {
  LockCheck check = locked_at(0.0);
  check.on_sample(1.0, kBad);
  check.on_sample(1.05, kBad);
  EXPECT_EQ(check.state(1.6), LockState::Unverified);
  check.on_sample(1.6, kBad);
  EXPECT_EQ(check.state(1.6), LockState::Stale);
}

TEST(LockCheck, StaleLatchesUntilReLock) {
  LockCheck check = locked_at(0.0);
  check.on_sample(1.0, kBad);
  check.on_sample(1.25, kBad);
  check.on_sample(1.5, kBad);
  ASSERT_EQ(check.state(1.5), LockState::Stale);
  check.on_sample(1.6, kGood);
  EXPECT_EQ(check.state(1.6), LockState::Stale);
  EXPECT_EQ(check.state(100.0), LockState::Stale);
  check.on_reset();
  EXPECT_EQ(check.state(100.0), LockState::Locking);
  check.on_locked(120.0);
  EXPECT_EQ(check.state(120.0), LockState::Ok);
  EXPECT_FALSE(check.last().has_value());
}

// Two poor frames around an occlusion must not latch stale on their own.
TEST(LockCheck, StaleNeedsMinExceedSamples) {
  LockCheck check = locked_at(0.0);
  check.on_sample(1.0, kBad);
  check.on_sample(1.6, kBad);
  EXPECT_EQ(check.state(1.6), LockState::Ok);
  check.on_sample(1.65, kBad);
  EXPECT_EQ(check.state(1.65), LockState::Stale);
}

// While the arm moves, frames are seen but not judged: the state stays ok and the
// exceed timer and count are left alone.
TEST(LockCheck, SeenKeepsOkWithoutJudging) {
  LockCheck check = locked_at(0.0);
  check.on_seen(0.4);
  check.on_seen(0.8);
  EXPECT_EQ(check.state(0.8), LockState::Ok);
  EXPECT_FALSE(check.last().has_value());
  check.on_sample(1.0, kBad);
  check.on_seen(1.2);
  check.on_sample(1.3, kBad);
  check.on_sample(1.5, kBad);
  EXPECT_EQ(check.state(1.5), LockState::Stale);
}

TEST(LockCheck, SeenIgnoredWhileLockingAndKeepsStale) {
  LockCheck check;
  check.on_seen(1.0);
  EXPECT_EQ(check.state(1.0), LockState::Locking);
  check.on_locked(2.0);
  check.on_sample(3.0, kBad);
  check.on_sample(3.25, kBad);
  check.on_sample(3.5, kBad);
  check.on_seen(3.6);
  EXPECT_EQ(check.state(3.6), LockState::Stale);
}

TEST(RobotStill, SlowIsStillFastIsNot) {
  const spine_camera_lock::LockCheckLimits limits;  // 10 mm/s, 3 deg/s
  Eigen::Isometry3d later = some_pose();
  later.translation() += Eigen::Vector3d(0.0004, 0.0, 0.0);  // 0.4 mm in 50 ms: 8 mm/s
  EXPECT_TRUE(spine_camera_lock::robot_still(some_pose(), later, 0.05, limits));
  later.translation() += Eigen::Vector3d(0.0002, 0.0, 0.0);  // 0.6 mm in 50 ms: 12 mm/s
  EXPECT_FALSE(spine_camera_lock::robot_still(some_pose(), later, 0.05, limits));
  Eigen::Isometry3d turned = some_pose();
  turned.linear() = turned.linear() * Eigen::AngleAxisd(0.2 * M_PI / 180.0, Eigen::Vector3d::UnitX());
  EXPECT_FALSE(spine_camera_lock::robot_still(some_pose(), turned, 0.05, limits));  // 4 deg/s
}

TEST(LockCheck, StateNames) {
  EXPECT_STREQ(spine_camera_lock::to_string(LockState::Locking), "locking");
  EXPECT_STREQ(spine_camera_lock::to_string(LockState::Ok), "ok");
  EXPECT_STREQ(spine_camera_lock::to_string(LockState::Unverified), "unverified");
  EXPECT_STREQ(spine_camera_lock::to_string(LockState::Stale), "stale");
}
