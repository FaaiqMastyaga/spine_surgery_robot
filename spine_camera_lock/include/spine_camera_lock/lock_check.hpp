// Camera lock consistency check. Pure logic, no ROS.
//
// After the base <- camera lock is set, every end-effector frame gives two estimates of the
// marker holder's pose in the robot base: the lock times the camera's marker fit (predicted),
// and forward kinematics (measured). lock_residual() is the gap between them. LockCheck turns
// the gaps into a state: a gap over the limits for stale_after_s (and min_exceed_samples)
// without a break means the camera or the robot base moved (or the marker holder slipped), and
// stays stale until re-lock. Frames taken while the arm moves are only "seen", never judged:
// camera latency makes the gap grow with speed (robot_still()).
#pragma once

#include <Eigen/Geometry>

#include <cmath>
#include <optional>

namespace spine_camera_lock {

struct LockResidual {
  double position_mm;
  double angle_deg;
};

// Position: |p_pred - p_meas| in mm. Angle: rotation angle of R_pred^T * R_meas in degrees.
inline LockResidual lock_residual(const Eigen::Isometry3d& predicted, const Eigen::Isometry3d& measured) {
  const double position_mm = (predicted.translation() - measured.translation()).norm() * 1000.0;
  const Eigen::AngleAxisd delta(predicted.linear().transpose() * measured.linear());
  return {position_mm, delta.angle() * 180.0 / M_PI};
}

struct LockCheckLimits {
  double max_position_mm = 3.0;
  double max_angle_deg = 1.5;
  double stale_after_s = 0.5;
  double unverified_after_s = 0.5;
  int min_exceed_samples = 3;          // exceeding samples needed, besides stale_after_s
  double max_check_speed_mm_s = 10.0;  // faster than this, a frame is seen but not judged
  double max_check_rot_dps = 3.0;
};

// Whether the marker holder moved slower than the check limits between two FK poses dt_s apart.
inline bool robot_still(const Eigen::Isometry3d& before, const Eigen::Isometry3d& now, double dt_s,
                        const LockCheckLimits& limits) {
  const LockResidual motion = lock_residual(before, now);
  return motion.position_mm / dt_s <= limits.max_check_speed_mm_s &&
         motion.angle_deg / dt_s <= limits.max_check_rot_dps;
}

enum class LockState { Locking, Ok, Unverified, Stale };

inline const char* to_string(LockState s) {
  switch (s) {
    case LockState::Locking: return "locking";
    case LockState::Ok: return "ok";
    case LockState::Unverified: return "unverified";
    case LockState::Stale: return "stale";
  }
  return "unknown";
}

// Times are seconds on a monotonic clock supplied by the caller.
class LockCheck {
 public:
  explicit LockCheck(LockCheckLimits limits = {}) : limits_(limits) {}

  // The lock was just set: Ok, with no stale latch, no exceed timer and no samples yet.
  // The lock time counts as a fresh sample, so the state is not Unverified right away.
  void on_locked(double now_s) {
    locked_ = true;
    stale_ = false;
    exceed_since_.reset();
    exceed_count_ = 0;
    last_.reset();
    last_sample_s_ = now_s;
  }

  // The lock is being collected again.
  void on_reset() {
    locked_ = false;
    stale_ = false;
    exceed_since_.reset();
    exceed_count_ = 0;
    last_.reset();
  }

  // The tool was seen but the frame is not judged (the arm is moving): not Unverified.
  void on_seen(double now_s) {
    if (locked_) {
      last_sample_s_ = now_s;
    }
  }

  void on_sample(double now_s, const LockResidual& r) {
    if (!locked_) {
      return;
    }
    last_ = r;
    last_sample_s_ = now_s;
    if (r.position_mm > limits_.max_position_mm || r.angle_deg > limits_.max_angle_deg) {
      // A gap in samples does not break "continuously": only a sample within limits does.
      if (!exceed_since_) {
        exceed_since_ = now_s;
      }
      ++exceed_count_;
      if (now_s - *exceed_since_ >= limits_.stale_after_s && exceed_count_ >= limits_.min_exceed_samples) {
        stale_ = true;
      }
    } else {
      exceed_since_.reset();
      exceed_count_ = 0;
    }
  }

  LockState state(double now_s) const {
    if (!locked_) {
      return LockState::Locking;
    }
    if (stale_) {
      return LockState::Stale;
    }
    if (now_s - last_sample_s_ > limits_.unverified_after_s) {
      return LockState::Unverified;
    }
    return LockState::Ok;
  }

  // The latest sample since the lock, if any.
  std::optional<LockResidual> last() const { return last_; }

 private:
  LockCheckLimits limits_;
  bool locked_ = false;
  bool stale_ = false;
  std::optional<double> exceed_since_;
  int exceed_count_ = 0;
  std::optional<LockResidual> last_;
  double last_sample_s_ = 0.0;
};

}  // namespace spine_camera_lock
