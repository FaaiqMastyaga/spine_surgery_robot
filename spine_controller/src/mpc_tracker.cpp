// LTV-MPC tracker: drives the tool frame to one target pose given in the base frame, through
// MoveIt Servo twist commands. The target comes from one topic (the align executive streams it);
// an optional twist topic adds a feed-forward. The model and reference are the pure functions of
// mpc_model.hpp; this node only wires topics, TF, parameters and the solver.
//
// Safety: with no target, or a target older than target_timeout_s, the node publishes a zero
// twist, so a dead or silent executive stops the robot.
#include <rclcpp/rclcpp.hpp>
#include <rcl_interfaces/msg/set_parameters_result.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <moveit/robot_model_loader/robot_model_loader.h>
#include <moveit/robot_state/robot_state.h>
#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <algorithm>
#include <stdexcept>
#include <string>
#include <sched.h>
#include "spine_controller/mpc_model.hpp"
#include "spine_controller/mpc_osqp_solver.hpp"

using namespace std::chrono_literals;

namespace spine_controller {

namespace {
// The first-order lag between a commanded and an achieved twist, as identified in the thesis.
constexpr double kTwistLagTau = 0.05;

// A ratio above 1 would claim the arm outruns its command; 0 or below would make the model uncontrollable.
bool validSpeedRatio(double r) { return r > 0.0 && r <= 1.0; }

Eigen::Vector3d toEigen(const geometry_msgs::msg::Vector3& v) { return {v.x, v.y, v.z}; }
Eigen::Vector3d toEigen(const geometry_msgs::msg::Point& p) { return {p.x, p.y, p.z}; }
Eigen::Quaterniond toEigen(const geometry_msgs::msg::Quaternion& q) {
    return Eigen::Quaterniond(q.w, q.x, q.y, q.z).normalized();
}
}  // namespace

class MPCTracker : public rclcpp::Node {
public:
    MPCTracker(const rclcpp::NodeOptions& options) : Node("mpc_tracking", options)
    {
        this->declare_parameter<double>("control_loop_rate", 100.0);
        this->declare_parameter<double>("max_linear_vel", 0.4);
        this->declare_parameter<double>("max_angular_vel", 0.8);
        this->declare_parameter<int>("mpc_horizon", 10);
        this->declare_parameter<std::vector<double>>("mpc_q_diagonal",
            {20.0, 20.0, 20.0, 20.0, 20.0, 20.0, 0.1, 0.1, 0.1, 0.1, 0.1, 0.1});
        this->declare_parameter<std::vector<double>>("mpc_r_diagonal",
            {0.002, 0.002, 0.002, 0.002, 0.002, 0.002});
        this->declare_parameter<std::string>("base_frame", "elfin_base_link");
        this->declare_parameter<std::string>("tool_frame", "pen_tip_link");
        this->declare_parameter<std::string>("move_group", "elfin_arm");
        this->declare_parameter<std::string>("target_pose_topic", "/align/target_pose");
        this->declare_parameter<std::string>("target_twist_topic", "/align/target_twist");
        this->declare_parameter<double>("target_timeout_s", 0.1);
        this->declare_parameter<double>("mpc_twist_speed_ratio", 1.0);

        control_loop_rate_ = this->get_parameter("control_loop_rate").as_double();
        max_linear_vel_ = this->get_parameter("max_linear_vel").as_double();
        max_angular_vel_ = this->get_parameter("max_angular_vel").as_double();
        prediction_horizon_ = this->get_parameter("mpc_horizon").as_int();
        base_frame_ = this->get_parameter("base_frame").as_string();
        tool_frame_ = this->get_parameter("tool_frame").as_string();
        move_group_ = this->get_parameter("move_group").as_string();
        target_timeout_s_ = this->get_parameter("target_timeout_s").as_double();
        twist_speed_ratio_ = this->get_parameter("mpc_twist_speed_ratio").as_double();
        if (!validSpeedRatio(twist_speed_ratio_)) {
            throw std::invalid_argument("mpc_twist_speed_ratio must be in (0, 1], got " +
                                        std::to_string(twist_speed_ratio_));
        }
        const double control_loop_period_ms = 1000.0 / control_loop_rate_;

        param_callback_handle_ = this->add_on_set_parameters_callback(
            std::bind(&MPCTracker::parameters_callback, this, std::placeholders::_1));

        tf_buffer_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());
        tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

        actual_pose_pub_ = this->create_publisher<geometry_msgs::msg::PoseStamped>("/tracking/state/actual_pose", 10);
        actual_twist_pub_ = this->create_publisher<geometry_msgs::msg::TwistStamped>("/tracking/state/actual_twist", 10);
        ref_pose_pub_ = this->create_publisher<geometry_msgs::msg::PoseStamped>("/tracking/state/ref_pose", 10);
        ref_twist_pub_ = this->create_publisher<geometry_msgs::msg::TwistStamped>("/tracking/state/ref_twist", 10);
        command_twist_pub_ = this->create_publisher<geometry_msgs::msg::TwistStamped>("/tracking/state/command_twist", 10);
        servo_twist_pub_ = this->create_publisher<geometry_msgs::msg::TwistStamped>("/tracking/delta_twist_cmds", 10);

        target_pose_sub_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
            this->get_parameter("target_pose_topic").as_string(), 10,
            [this](const geometry_msgs::msg::PoseStamped& msg) {
                latest_target_pose_ = msg;
                has_target_pose_ = true;
            });
        target_twist_sub_ = this->create_subscription<geometry_msgs::msg::TwistStamped>(
            this->get_parameter("target_twist_topic").as_string(), 10,
            [this](const geometry_msgs::msg::TwistStamped& msg) {
                latest_target_twist_ = msg;
                has_target_twist_ = true;
            });
        joint_state_sub_ = this->create_subscription<sensor_msgs::msg::JointState>(
            "/joint_states", 10,
            std::bind(&MPCTracker::joint_state_callback, this, std::placeholders::_1));

        init_mpc();
        last_time_ = this->get_clock()->now();

        control_timer_ = this->create_wall_timer(
            std::chrono::milliseconds(static_cast<int>(control_loop_period_ms)),
            std::bind(&MPCTracker::control_loop, this));

        RCLCPP_INFO(this->get_logger(), "MPC tracker loaded: %s -> %s, target on %s.",
                    base_frame_.c_str(), tool_frame_.c_str(),
                    this->get_parameter("target_pose_topic").as_string().c_str());
    }

private:
    // --- Inputs ---
    geometry_msgs::msg::PoseStamped latest_target_pose_;
    geometry_msgs::msg::TwistStamped latest_target_twist_;
    geometry_msgs::msg::Twist cartesian_twist_;
    bool has_target_pose_ = false;
    bool has_target_twist_ = false;
    bool target_stale_ = false;  // the target is too old, and that was logged
    rclcpp::Time stale_stamp_;   // when the last target before the gap was stamped

    // --- MPC ---
    int prediction_horizon_ = 10;
    Eigen::MatrixXd A_k_, B_, Q_, R_;
    std::unique_ptr<MpcOsqpSolver> mpc_solver_;

    std::shared_ptr<robot_model_loader::RobotModelLoader> robot_model_loader_;
    moveit::core::RobotModelPtr kinematic_model_;
    std::shared_ptr<moveit::core::RobotState> robot_state_;
    const moveit::core::JointModelGroup* joint_model_group_ = nullptr;

    // --- Parameters ---
    double control_loop_rate_, max_linear_vel_, max_angular_vel_, target_timeout_s_;
    double twist_speed_ratio_;  // model gain: the arm's steady speed / the commanded twist
    std::string base_frame_, tool_frame_, move_group_;

    std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr actual_pose_pub_;
    rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr actual_twist_pub_;
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr ref_pose_pub_;
    rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr ref_twist_pub_;
    rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr command_twist_pub_;
    rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr servo_twist_pub_;

    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr target_pose_sub_;
    rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr target_twist_sub_;
    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_state_sub_;
    rclcpp::TimerBase::SharedPtr control_timer_;
    rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_callback_handle_;

    rclcpp::Time last_time_;

    void init_mpc()
    {
        prediction_horizon_ = this->get_parameter("mpc_horizon").as_int();
        const std::vector<double> q_vec = this->get_parameter("mpc_q_diagonal").as_double_array();
        const std::vector<double> r_vec = this->get_parameter("mpc_r_diagonal").as_double_array();

        // State: [x, y, z, ex, ey, ez, vx, vy, vz, wx, wy, wz] (e: orientation error vector)
        Q_ = Eigen::MatrixXd::Zero(12, 12);
        if (q_vec.size() == 12) {
            for (int i = 0; i < 12; ++i) Q_(i, i) = q_vec[i];
        } else {
            RCLCPP_ERROR(this->get_logger(), "mpc_q_diagonal must have exactly 12 elements!");
        }
        R_ = Eigen::MatrixXd::Zero(6, 6);
        if (r_vec.size() == 6) {
            for (int i = 0; i < 6; ++i) R_(i, i) = r_vec[i];
        } else {
            RCLCPP_ERROR(this->get_logger(), "mpc_r_diagonal must have exactly 6 elements!");
        }

        mpc_solver_ = std::make_unique<MpcOsqpSolver>(prediction_horizon_, 12, 6);
        mpc_solver_->setWeights(Q_, R_);
    }

    rcl_interfaces::msg::SetParametersResult parameters_callback(const std::vector<rclcpp::Parameter>& parameters)
    {
        rcl_interfaces::msg::SetParametersResult result;
        result.successful = true;
        result.reason = "success";

        bool update_horizon = false;
        bool update_weights = false;

        for (const auto& param : parameters) {
            if (param.get_name() == "max_linear_vel") {
                max_linear_vel_ = param.as_double();
            } else if (param.get_name() == "max_angular_vel") {
                max_angular_vel_ = param.as_double();
            } else if (param.get_name() == "target_timeout_s") {
                target_timeout_s_ = param.as_double();
            } else if (param.get_name() == "mpc_twist_speed_ratio") {
                if (!validSpeedRatio(param.as_double())) {
                    result.successful = false;
                    result.reason = "mpc_twist_speed_ratio must be in (0, 1]";
                    return result;
                }
                twist_speed_ratio_ = param.as_double();
            } else if (param.get_name() == "mpc_horizon") {
                const int new_h = param.as_int();
                if (new_h > 0 && new_h != prediction_horizon_) {
                    prediction_horizon_ = new_h;
                    update_horizon = true;
                }
            } else if (param.get_name() == "mpc_q_diagonal") {
                const std::vector<double> q_vec = param.as_double_array();
                if (q_vec.size() == 12) {
                    for (int i = 0; i < 12; ++i) Q_(i, i) = q_vec[i];
                    update_weights = true;
                }
            } else if (param.get_name() == "mpc_r_diagonal") {
                const std::vector<double> r_vec = param.as_double_array();
                if (r_vec.size() == 6) {
                    for (int i = 0; i < 6; ++i) R_(i, i) = r_vec[i];
                    update_weights = true;
                }
            }
        }

        if (mpc_solver_) {
            if (update_horizon) {
                mpc_solver_->updateHorizon(prediction_horizon_, Q_, R_);
                RCLCPP_INFO(this->get_logger(), "MPC horizon updated live to %d", prediction_horizon_);
            } else if (update_weights) {
                mpc_solver_->setWeights(Q_, R_);
                RCLCPP_INFO(this->get_logger(), "MPC weights updated live");
            }
        }
        return result;
    }

    void joint_state_callback(const sensor_msgs::msg::JointState::SharedPtr msg)
    {
        if (!robot_state_ || !joint_model_group_) return;
        if (msg->velocity.empty()) return;  // the hardware sometimes drops the velocity field

        robot_state_->setVariablePositions(msg->name, msg->position);
        robot_state_->setVariableVelocities(msg->name, msg->velocity);
        robot_state_->update();  // forward kinematics for the new state

        Eigen::MatrixXd jacobian;
        robot_state_->getJacobian(joint_model_group_, kinematic_model_->getLinkModel(tool_frame_),
                                  Eigen::Vector3d::Zero(), jacobian);
        Eigen::VectorXd joint_velocities;
        robot_state_->copyJointGroupVelocities(joint_model_group_, joint_velocities);
        const Eigen::VectorXd cartesian_twist = jacobian * joint_velocities;

        geometry_msgs::msg::TwistStamped twist_msg;
        twist_msg.header.stamp = this->get_clock()->now();
        twist_msg.header.frame_id = base_frame_;
        twist_msg.twist.linear.x = cartesian_twist(0);
        twist_msg.twist.linear.y = cartesian_twist(1);
        twist_msg.twist.linear.z = cartesian_twist(2);
        twist_msg.twist.angular.x = cartesian_twist(3);
        twist_msg.twist.angular.y = cartesian_twist(4);
        twist_msg.twist.angular.z = cartesian_twist(5);
        cartesian_twist_ = twist_msg.twist;
        actual_twist_pub_->publish(twist_msg);
    }

    void publish_stop(const rclcpp::Time& stamp)
    {
        geometry_msgs::msg::TwistStamped stop_twist;
        stop_twist.header.stamp = stamp;
        stop_twist.header.frame_id = base_frame_;
        servo_twist_pub_->publish(stop_twist);
        command_twist_pub_->publish(stop_twist);
    }

    void load_robot_model()
    {
        robot_model_loader_ = std::make_shared<robot_model_loader::RobotModelLoader>(
            this->shared_from_this(), "robot_description");
        kinematic_model_ = robot_model_loader_->getModel();
        if (!kinematic_model_) {
            RCLCPP_ERROR(this->get_logger(), "Failed to load robot model: no measured twist feedback.");
            return;
        }
        robot_state_ = std::make_shared<moveit::core::RobotState>(kinematic_model_);
        joint_model_group_ = kinematic_model_->getJointModelGroup(move_group_);
        if (!joint_model_group_ || !kinematic_model_->getLinkModel(tool_frame_)) {
            RCLCPP_ERROR(this->get_logger(), "Robot model has no group '%s' or link '%s'.",
                         move_group_.c_str(), tool_frame_.c_str());
            joint_model_group_ = nullptr;
            return;
        }
        RCLCPP_INFO(this->get_logger(), "Robot model loaded for Jacobian calculations.");
    }

    void control_loop()
    {
        if (!robot_model_loader_) load_robot_model();

        const rclcpp::Time current_time = this->get_clock()->now();
        const double dt = (current_time - last_time_).seconds();
        last_time_ = current_time;
        if (dt <= 0) return;

        // --- Target: present and fresh, or stop ---
        if (!has_target_pose_) {
            publish_stop(current_time);
            return;
        }
        const double target_age = (current_time - rclcpp::Time(latest_target_pose_.header.stamp)).seconds();
        if (target_age > target_timeout_s_) {
            // Normal at the end of every move, so logged once; a dropout during a move shows up as
            // this line followed by a short "Target back" gap.
            if (!target_stale_) {
                RCLCPP_WARN(this->get_logger(), "No fresh target for %.2f s: holding zero velocity.", target_age);
                target_stale_ = true;
                stale_stamp_ = latest_target_pose_.header.stamp;
            }
            publish_stop(current_time);
            return;
        }
        if (target_stale_) {
            RCLCPP_INFO(this->get_logger(), "Target back after %.2f s: tracking.",
                        (current_time - stale_stamp_).seconds());
            target_stale_ = false;
        }
        if (latest_target_pose_.header.frame_id != base_frame_) {
            RCLCPP_ERROR_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
                "Target is in frame '%s', expected '%s': halting.",
                latest_target_pose_.header.frame_id.c_str(), base_frame_.c_str());
            publish_stop(current_time);
            return;
        }

        try {
            // --- Current state ---
            const geometry_msgs::msg::TransformStamped current_transform =
                tf_buffer_->lookupTransform(base_frame_, tool_frame_, tf2::TimePointZero);
            const Eigen::Vector3d p_current = toEigen(current_transform.transform.translation);
            const Eigen::Quaterniond q_current = toEigen(current_transform.transform.rotation);
            const Eigen::Vector3d p_target = toEigen(latest_target_pose_.pose.position);
            const Eigen::Quaterniond q_target = toEigen(latest_target_pose_.pose.orientation);

            const Eigen::VectorXd x_k = mpc_model::stateVector(
                p_current, q_current, q_target, toEigen(cartesian_twist_.linear), toEigen(cartesian_twist_.angular));

            // --- Reference: the target, plus its feed-forward twist when fresh ---
            Eigen::Vector3d ff_linear = Eigen::Vector3d::Zero();
            Eigen::Vector3d ff_angular = Eigen::Vector3d::Zero();
            if (has_target_twist_ &&
                (current_time - rclcpp::Time(latest_target_twist_.header.stamp)).seconds() <= target_timeout_s_) {
                ff_linear = toEigen(latest_target_twist_.twist.linear);
                ff_angular = toEigen(latest_target_twist_.twist.angular);
            }
            const Eigen::MatrixXd R_ref =
                mpc_model::holdReference(p_target, ff_linear, ff_angular, prediction_horizon_, dt);

            // --- Solve ---
            mpc_model::buildModel(dt, kTwistLagTau, twist_speed_ratio_, A_k_, B_);
            Eigen::VectorXd u_optimal(6);
            Eigen::VectorXd u_max(6);
            u_max << max_linear_vel_, max_linear_vel_, max_linear_vel_,
                     max_angular_vel_, max_angular_vel_, max_angular_vel_;
            const Eigen::VectorXd u_min = -u_max;
            if (!mpc_solver_->solve(A_k_, B_, x_k, R_ref, u_min, u_max, u_optimal)) {
                RCLCPP_ERROR_THROTTLE(this->get_logger(), *this->get_clock(), 1000, "MPC solver failed: halting.");
                publish_stop(current_time);
                return;
            }

            // --- State publishing ---
            geometry_msgs::msg::PoseStamped actual_pose_msg;
            actual_pose_msg.header.stamp = current_time;
            actual_pose_msg.header.frame_id = base_frame_;
            actual_pose_msg.pose.position.x = p_current.x();
            actual_pose_msg.pose.position.y = p_current.y();
            actual_pose_msg.pose.position.z = p_current.z();
            actual_pose_msg.pose.orientation = current_transform.transform.rotation;
            actual_pose_pub_->publish(actual_pose_msg);

            geometry_msgs::msg::PoseStamped ref_pose_msg = latest_target_pose_;
            ref_pose_msg.header.stamp = current_time;
            ref_pose_pub_->publish(ref_pose_msg);

            geometry_msgs::msg::TwistStamped ref_twist_msg;
            ref_twist_msg.header.stamp = current_time;
            ref_twist_msg.header.frame_id = base_frame_;
            ref_twist_msg.twist.linear.x = ff_linear.x();
            ref_twist_msg.twist.linear.y = ff_linear.y();
            ref_twist_msg.twist.linear.z = ff_linear.z();
            ref_twist_msg.twist.angular.x = ff_angular.x();
            ref_twist_msg.twist.angular.y = ff_angular.y();
            ref_twist_msg.twist.angular.z = ff_angular.z();
            ref_twist_pub_->publish(ref_twist_msg);

            // --- Command (clamped again: the hard caps) ---
            geometry_msgs::msg::TwistStamped cmd_twist;
            cmd_twist.header.stamp = current_time;
            cmd_twist.header.frame_id = base_frame_;
            cmd_twist.twist.linear.x = std::clamp(u_optimal(0), -max_linear_vel_, max_linear_vel_);
            cmd_twist.twist.linear.y = std::clamp(u_optimal(1), -max_linear_vel_, max_linear_vel_);
            cmd_twist.twist.linear.z = std::clamp(u_optimal(2), -max_linear_vel_, max_linear_vel_);
            cmd_twist.twist.angular.x = std::clamp(u_optimal(3), -max_angular_vel_, max_angular_vel_);
            cmd_twist.twist.angular.y = std::clamp(u_optimal(4), -max_angular_vel_, max_angular_vel_);
            cmd_twist.twist.angular.z = std::clamp(u_optimal(5), -max_angular_vel_, max_angular_vel_);
            servo_twist_pub_->publish(cmd_twist);
            command_twist_pub_->publish(cmd_twist);

        } catch (const tf2::TransformException& ex) {
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
                "Tool frame TF missing (%s -> %s): %s", base_frame_.c_str(), tool_frame_.c_str(), ex.what());
            publish_stop(current_time);
        }
    }
};

}  // namespace spine_controller

int main(int argc, char* argv[])
{
    // Real-time priority for the control loop (needs the privileges start_robot.sh grants).
    struct sched_param param;
    param.sched_priority = 90;
    if (sched_setscheduler(0, SCHED_FIFO, &param) == -1) {
        perror("Failed to set Real-Time Priority for MPC Tracker. Are you running as root?");
    }

    rclcpp::init(argc, argv);
    rclcpp::NodeOptions options;
    auto node = std::make_shared<spine_controller::MPCTracker>(options);
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
