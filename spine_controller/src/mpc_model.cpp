#include "spine_controller/mpc_model.hpp"

#include <cmath>

namespace spine_controller {
namespace mpc_model {

Eigen::Vector3d orientationError(const Eigen::Quaterniond& current, const Eigen::Quaterniond& target) {
  Eigen::Quaterniond q = current.normalized() * target.normalized().inverse();
  if (q.w() < 0.0) {
    q.coeffs() = -q.coeffs();  // same rotation, the short way round
  }
  const double sin_half = q.vec().norm();
  if (sin_half < 1e-12) {
    return Eigen::Vector3d::Zero();
  }
  const double angle = 2.0 * std::atan2(sin_half, q.w());
  return q.vec() / sin_half * angle;
}

void buildModel(double dt, double tau, double gain, Eigen::MatrixXd& A, Eigen::MatrixXd& B) {
  const double alpha = dt / tau;
  A = Eigen::MatrixXd::Zero(12, 12);
  A.topLeftCorner(6, 6) = Eigen::MatrixXd::Identity(6, 6);
  A.topRightCorner(6, 6) = Eigen::MatrixXd::Identity(6, 6) * dt;
  A.bottomRightCorner(6, 6) = (1.0 - alpha) * Eigen::MatrixXd::Identity(6, 6);
  B = Eigen::MatrixXd::Zero(12, 6);
  B.bottomRows(6) = alpha * gain * Eigen::MatrixXd::Identity(6, 6);
}

Eigen::VectorXd stateVector(const Eigen::Vector3d& position, const Eigen::Quaterniond& current,
                            const Eigen::Quaterniond& target, const Eigen::Vector3d& linear_vel,
                            const Eigen::Vector3d& angular_vel) {
  Eigen::VectorXd x(12);
  x << position, orientationError(current, target), linear_vel, angular_vel;
  return x;
}

Eigen::MatrixXd holdReference(const Eigen::Vector3d& target_position, const Eigen::Vector3d& ff_linear,
                              const Eigen::Vector3d& ff_angular, int horizon, double dt) {
  Eigen::MatrixXd R(12, horizon);
  for (int i = 0; i < horizon; ++i) {
    const double t = i * dt;
    R.col(i) << target_position + ff_linear * t, ff_angular * t, ff_linear, ff_angular;
  }
  return R;
}

}  // namespace mpc_model
}  // namespace spine_controller
