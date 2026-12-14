// The MPC's model and reference, as pure functions (no ROS), so they can be tested.
//
// State x (12): [position (3), orientation error (3), linear velocity (3), angular velocity (3)],
// all in the base frame. The orientation error is the rotation vector of current * target^-1:
// zero at the target, the shortest way round, with no roll/pitch/yaw singularity. Its rate is
// the angular velocity (exact at zero error, close for small errors), so the orientation rows of
// the model need no RPY-rate mapping.
//
// Input u (6): the commanded twist [v (3), w (3)]. The velocity follows it through a first-order
// lag tau and settles at gain * u: through MoveIt Servo the Elfin reaches only a fraction of each
// commanded twist (about 0.12 at publish_period 0.010, measured 2026-12-14).
#pragma once

#include <Eigen/Dense>
#include <Eigen/Geometry>

namespace spine_controller {
namespace mpc_model {

// Rotation vector of current * target^-1, base frame, norm in [0, pi].
Eigen::Vector3d orientationError(const Eigen::Quaterniond& current, const Eigen::Quaterniond& target);

// Discrete model x+ = A x + B u for one step dt: A 12x12, B 12x6. gain: steady velocity / command.
void buildModel(double dt, double tau, double gain, Eigen::MatrixXd& A, Eigen::MatrixXd& B);

// [position, orientationError(current, target), linear_vel, angular_vel].
Eigen::VectorXd stateVector(const Eigen::Vector3d& position, const Eigen::Quaterniond& current,
                            const Eigen::Quaterniond& target, const Eigen::Vector3d& linear_vel,
                            const Eigen::Vector3d& angular_vel);

// 12 x horizon reference. Column i: [target_position + ff_linear*i*dt, ff_angular*i*dt,
// ff_linear, ff_angular]: the orientation reference is the error the target is expected to
// drift by (zero when holding still).
Eigen::MatrixXd holdReference(const Eigen::Vector3d& target_position, const Eigen::Vector3d& ff_linear,
                              const Eigen::Vector3d& ff_angular, int horizon, double dt);

}  // namespace mpc_model
}  // namespace spine_controller
