#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <tf2_ros/static_transform_broadcaster.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_ros/buffer.h>
#include <tf2_eigen/tf2_eigen.hpp>
#include <std_srvs/srv/trigger.hpp>
#include "aimooe_msgs/msg/tool_array.hpp"
#include "spine_interfaces/msg/alignment_telemetry.hpp"
#include "spine_interfaces/msg/camera_lock_status.hpp"
#include "spine_camera_lock/lock_check.hpp"

#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <chrono>
#include <cmath>
#include <limits>
#include <string>
#include <vector>

using namespace std::chrono_literals;

namespace spine_camera_lock {

class RigidBodyAligner : public rclcpp::Node {
public:
    RigidBodyAligner() : Node("rigid_body_aligner") {
        // --- Declare Parameters ---
        this->declare_parameter<std::string>("tool_name", "");
        this->declare_parameter<std::vector<double>>("ordered_cad_points", std::vector<double>{});
        this->declare_parameter<std::vector<double>>("ordered_marker_distances", std::vector<double>{});
        this->declare_parameter<std::string>("align_camera", "");
        // Camera lock consistency check (pivot mode): config/lock_check.yaml
        LockCheckLimits limits;
        check_period_s = 1.0 / this->declare_parameter<double>("check_rate_hz", 20.0);
        limits.max_position_mm = this->declare_parameter<double>("max_position_mm", limits.max_position_mm);
        limits.max_angle_deg = this->declare_parameter<double>("max_angle_deg", limits.max_angle_deg);
        limits.stale_after_s = this->declare_parameter<double>("stale_after_s", limits.stale_after_s);
        limits.unverified_after_s = this->declare_parameter<double>("unverified_after_s", limits.unverified_after_s);
        limits.min_exceed_samples = static_cast<int>(
            this->declare_parameter<int64_t>("min_exceed_samples", limits.min_exceed_samples));
        limits.max_check_speed_mm_s = this->declare_parameter<double>("max_check_speed_mm_s", limits.max_check_speed_mm_s);
        limits.max_check_rot_dps = this->declare_parameter<double>("max_check_rot_dps", limits.max_check_rot_dps);
        min_check_markers = static_cast<size_t>(this->declare_parameter<int64_t>("min_check_markers", 4));
        lock_limits = limits;
        lock_check = LockCheck(limits);
        
        // --- Get Parameters ---
        tool_name = this->get_parameter("tool_name").as_string();
        align_camera = this->get_parameter("align_camera").as_string();
        actual_distances = this->get_parameter("ordered_marker_distances").as_double_array();

        std::vector<double> cad_points_flat = this->get_parameter("ordered_cad_points").as_double_array();
        if (cad_points_flat.empty() || cad_points_flat.size() % 3 != 0) {
            RCLCPP_ERROR(this->get_logger(), "Invalid or missing CAD points.");
            throw std::runtime_error("Missing calibrated CAD points.");
        }

        // Reshape flat vector into Nx3 matrix
        total_markers = cad_points_flat.size() / 3;
        cad_points.resize(total_markers, 3);
        for (int i = 0; i < total_markers; ++i) {
            cad_points(i, 0) = cad_points_flat[i*3 + 0];
            cad_points(i, 1) = cad_points_flat[i*3 + 1];
            cad_points(i, 2) = cad_points_flat[i*3 + 2];
        }

        // --- Setup TF2 ---
        tf_static_broadcaster = std::make_unique<tf2_ros::StaticTransformBroadcaster>(*this);
        tf_broadcaster = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
        tf_buffer = std::make_unique<tf2_ros::Buffer>(this->get_clock());
        tf_listener = std::make_unique<tf2_ros::TransformListener>(*tf_buffer); 

        // --- Subscriber ---
        tool_info_sub = this->create_subscription<aimooe_msgs::msg::ToolArray>(
            "/aimooe/tool_info", 10,
            std::bind(&RigidBodyAligner::tool_info_callback, this, std::placeholders::_1)
        );

        // --- Publisher ---
        telemetry_pub = this->create_publisher<spine_interfaces::msg::AlignmentTelemetry>("~/tracking_telemetry", 10);

        // --- Service: re-run the base<-camera calibration (pivot mode only) ---
        if (align_camera == "pivot") {
            lock_status_pub = this->create_publisher<spine_interfaces::msg::CameraLockStatus>("/camera_lock/status", 10);
            lock_status_timer = this->create_wall_timer(100ms, [this]() { publish_lock_status(); });
            reset_camera_lock_srv = this->create_service<std_srvs::srv::Trigger>(
                "~/reset_camera_lock",
                std::bind(&RigidBodyAligner::reset_camera_lock_callback, this,
                          std::placeholders::_1, std::placeholders::_2));
        }

        RCLCPP_INFO(this->get_logger(), "C++ Aligner Started for: %s | Camera Mode: %s", tool_name.c_str(), align_camera.c_str());
    }

private:
    std::string tool_name;
    Eigen::MatrixXd cad_points;
    std::vector<double> actual_distances;
    int total_markers;
    std::string align_camera;

    std::unique_ptr<tf2_ros::StaticTransformBroadcaster> tf_static_broadcaster;
    std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster;
    std::unique_ptr<tf2_ros::Buffer> tf_buffer;
    std::unique_ptr<tf2_ros::TransformListener> tf_listener;
    rclcpp::Subscription<aimooe_msgs::msg::ToolArray>::SharedPtr tool_info_sub;
    rclcpp::Publisher<spine_interfaces::msg::AlignmentTelemetry>::SharedPtr telemetry_pub;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr reset_camera_lock_srv;
    rclcpp::Publisher<spine_interfaces::msg::CameraLockStatus>::SharedPtr lock_status_pub;
    rclcpp::TimerBase::SharedPtr lock_status_timer;

    // --- Camera lock consistency check (pivot mode, after the lock) ---
    LockCheckLimits lock_limits;
    LockCheck lock_check;
    size_t min_check_markers = 4;
    double check_period_s = 0.05;
    double last_check_s = -std::numeric_limits<double>::infinity();
    LockState last_reported_state = LockState::Locking;

    // --- State Machine Variable for Camera Alignment ---
    bool is_camera_locked = false;
    int camera_sample_count = 0;
    Eigen::Vector3d cam_trans_sum = Eigen::Vector3d::Zero();
    Eigen::Vector4d cam_quat_sum = Eigen::Vector4d::Zero();
    Eigen::Isometry3d T_base_cam_locked = Eigen::Isometry3d::Identity();
    geometry_msgs::msg::TransformStamped static_cam_tf;

    const int MAX_SAMPLE_COUNT = 500;

    // Drops the locked base<-camera transform and starts collecting samples again.
    // The previous static TF stays on /tf_static until the new one replaces it
    // (tf2 cannot retract a static transform), so hold the robot still and keep
    // the end effector visible until "CAMERA TRANSFORM LOCKED" is logged again.
    void reset_camera_lock_callback(
        const std::shared_ptr<std_srvs::srv::Trigger::Request> /*request*/,
        std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
        const bool was_locked = is_camera_locked;
        is_camera_locked = false;
        camera_sample_count = 0;
        cam_trans_sum.setZero();
        cam_quat_sum.setZero();
        lock_check.on_reset();
        publish_lock_status();

        response->success = true;
        response->message = was_locked
            ? "Camera lock reset. Recollecting " + std::to_string(MAX_SAMPLE_COUNT) + " samples."
            : "Camera was not locked yet. Sample collection restarted.";
        RCLCPP_WARN(this->get_logger(), "=== CAMERA LOCK RESET === %s", response->message.c_str());
    }

    static double steady_now_s() {
        return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
    }

    // Publishes the check's state; logs every change, and a WARN on entering stale.
    void publish_lock_status() {
        if (!lock_status_pub) {
            return;
        }
        const LockState state = lock_check.state(steady_now_s());
        const auto last = lock_check.last();
        const double nan = std::numeric_limits<double>::quiet_NaN();
        const double pos_mm = last ? last->position_mm : nan;
        const double ang_deg = last ? last->angle_deg : nan;

        if (state != last_reported_state) {
            RCLCPP_INFO(this->get_logger(), "Camera lock check: %s -> %s (%.1f mm, %.1f deg)",
                        to_string(last_reported_state), to_string(state), pos_mm, ang_deg);
            if (state == LockState::Stale) {
                RCLCPP_WARN(this->get_logger(),
                    "CAMERA LOCK STALE: %.1f mm, %.1f deg from the lock. The camera or robot base moved, "
                    "or the end-effector marker slipped. Find the cause, then call ~/reset_camera_lock.",
                    pos_mm, ang_deg);
            }
            last_reported_state = state;
        }

        spine_interfaces::msg::CameraLockStatus msg;
        msg.header.stamp = this->get_clock()->now();
        msg.header.frame_id = "elfin_base_link";
        msg.state = to_string(state);
        msg.position_error_mm = pos_mm;
        msg.angle_error_deg = ang_deg;
        lock_status_pub->publish(msg);
    }

    // One check sample: the lock times the marker fit against forward kinematics, at the camera stamp.
    // Fits from fewer than min_check_markers are not used (the state goes unverified). Frames taken
    // while the arm moves are only "seen": camera latency would make the gap grow with speed.
    void check_lock(const Eigen::Isometry3d& T_cad_to_cam, const builtin_interfaces::msg::Time& stamp,
                    size_t n_markers) {
        const double now = steady_now_s();
        if (n_markers < min_check_markers || now - last_check_s < check_period_s) {
            return;
        }
        last_check_s = now;
        constexpr double kMotionWindowS = 0.05;
        Eigen::Isometry3d measured, before;
        try {
            measured = tf2::transformToEigen(tf_buffer->lookupTransform(
                "elfin_base_link", "marker_holder_link", stamp, rclcpp::Duration::from_seconds(0.1)));
            before = tf2::transformToEigen(tf_buffer->lookupTransform(
                "elfin_base_link", "marker_holder_link",
                rclcpp::Time(stamp) - rclcpp::Duration::from_seconds(kMotionWindowS),
                rclcpp::Duration::from_seconds(0.0)));
        } catch (const tf2::TransformException & ex) {
            RCLCPP_DEBUG(this->get_logger(), "Lock check TF lookup failed: %s", ex.what());
            return;
        }
        if (!robot_still(before, measured, kMotionWindowS, lock_limits)) {
            lock_check.on_seen(steady_now_s());
        } else {
            const Eigen::Isometry3d predicted = T_base_cam_locked * T_cad_to_cam;
            lock_check.on_sample(steady_now_s(), lock_residual(predicted, measured));
        }
        publish_lock_status();
    }

    // Implementation of the Absolute Euclidean Error (MAE) from image_11e3bc.png
    double calculate_scale_mae(const std::vector<Eigen::Vector3d>& sensor_markers, const std::vector<int>& valid_indices) {
        if (actual_distances.empty() || actual_distances.size() != static_cast<size_t>(total_markers * total_markers)) {
            return -1.0; // Fail gracefully if YAML matrix is missing or wrong size
        }

        double sum_absolute_error = 0.0;
        int K = 0;

        // Iterate through all UNIQUE pairs of VISIBLE markers
        for (size_t i = 0; i < sensor_markers.size(); i++) {
            for (size_t j = i + 1; j < sensor_markers.size(); j++) {
                
                // 1. Calculate d_sensor (Live Euclidean distance)
                double d_sensor = (sensor_markers[i] - sensor_markers[j]).norm();

                // 2. Fetch d_actual safely using original CAD indices
                int idx_a = valid_indices[i];
                int idx_b = valid_indices[j];
                double d_actual = actual_distances[idx_a * total_markers + idx_b];

                // 3. Accumulate Error
                sum_absolute_error += std::abs(d_sensor - d_actual);
                K++;
            }
        }

        return (K > 0) ? (sum_absolute_error / K) : -1.0;
    }

    bool calculate_transform(const Eigen::MatrixXd& cad_pts, const Eigen::MatrixXd& cam_pts, Eigen::Isometry3d& transform_out, double& rms_error) {
        if (cad_pts.rows() != cam_pts.rows() || cad_pts.rows() < 3) return false;

        Eigen::RowVector3d centroid_cad = cad_pts.colwise().mean();
        Eigen::RowVector3d centroid_cam = cam_pts.colwise().mean();

        Eigen::MatrixXd centered_cad = cad_pts.rowwise() - centroid_cad;
        Eigen::MatrixXd centered_cam = cam_pts.rowwise() - centroid_cam;

        Eigen::Matrix3d H = centered_cad.transpose() * centered_cam;

        Eigen::JacobiSVD<Eigen::Matrix3d> svd(H, Eigen::ComputeFullU | Eigen::ComputeFullV);
        Eigen::Matrix3d R = svd.matrixV() * svd.matrixU().transpose();

        if (R.determinant() < 0) {
            Eigen::Matrix3d V = svd.matrixV();
            V.col(2) *= -1;
            R = V * svd.matrixU().transpose();
        }

        Eigen::Vector3d t = centroid_cam.transpose() - R * centroid_cad.transpose();

        transform_out.setIdentity();
        transform_out.linear() = R;
        transform_out.translation() = t;

        // Calulate RMS Error
        double squared_error_sum = 0.0;
        for (int i = 0; i < cad_pts.rows(); ++i) {
            Eigen::Vector3d transformed_cad = R * cad_pts.row(i).transpose() + t;
            squared_error_sum += (transformed_cad - cam_pts.row(i).transpose()).squaredNorm();
        }

        // Final RMSE
        rms_error = std::sqrt(squared_error_sum / cad_pts.rows());

        return true;
    }

    void tool_info_callback(const aimooe_msgs::msg::ToolArray::SharedPtr msg) {
        for (const auto& tool: msg->tools) {
            if (tool.tool_name == tool_name) {
                std::vector<Eigen::Vector3d> valid_cam_vec;
                std::vector<Eigen::Vector3d> valid_cad_vec;
                std::vector<int> valid_indices; // Track which specific markers are visible

                int iter_idx = 0;
                for (auto const& pt : tool.marker_points) {
                    if (!(pt.x == 0.0 && pt.y == 0.0 && pt.z == 0.0)) {
                        valid_cam_vec.push_back(Eigen::Vector3d(pt.x, pt.y, pt.z));
                        valid_cad_vec.push_back(cad_points.row(iter_idx));
                        valid_indices.push_back(iter_idx);
                    }
                    iter_idx++;
                }

                if (valid_cam_vec.size() >= 3) {
                    Eigen::MatrixXd valid_cam_points(valid_cam_vec.size(), 3);
                    Eigen::MatrixXd valid_cad_points(valid_cad_vec.size(), 3);
                    for (size_t i = 0; i < valid_cam_vec.size(); ++i) {
                        valid_cam_points.row(i) = valid_cam_vec[i];
                        valid_cad_points.row(i) = valid_cad_vec[i];
                    }

                    Eigen::Isometry3d T_cad_to_cam;
                    double rms_error = 0.0;

                    if (!calculate_transform(valid_cad_points, valid_cam_points, T_cad_to_cam, rms_error)) {
                        return;
                    }

                    // --- NEW: Calculate the Scale MAE ---
                    double scale_mae = calculate_scale_mae(valid_cam_vec, valid_indices);

                    if (rms_error < 0.005) {
                        
                        // Print the validation metrics so you can verify them live!
                        RCLCPP_DEBUG_THROTTLE(this->get_logger(), *this->get_clock(), 1000, 
                            "[%s] RMSE: %.5f m | Scale MAE: %.5f m", tool_name.c_str(), rms_error, scale_mae);

                        // 1. Broadcast standard tool tracking
                        geometry_msgs::msg::TransformStamped t_tool;
                        t_tool.header.stamp = msg->header.stamp;
                        t_tool.header.frame_id = "aimooe_camera_link";
                        t_tool.child_frame_id = tool_name + "_aligned";
                        
                        t_tool.transform.translation.x = T_cad_to_cam.translation().x();
                        t_tool.transform.translation.y = T_cad_to_cam.translation().y();
                        t_tool.transform.translation.z = T_cad_to_cam.translation().z();
    
                        Eigen::Quaterniond q_tool(T_cad_to_cam.linear());
                        t_tool.transform.rotation.x = q_tool.x();
                        t_tool.transform.rotation.y = q_tool.y();
                        t_tool.transform.rotation.z = q_tool.z();
                        t_tool.transform.rotation.w = q_tool.w();
                        
                        tf_broadcaster->sendTransform(t_tool);
                        
                        // Publish telemetry data
                        spine_interfaces::msg::AlignmentTelemetry telemetry_msg;
                        telemetry_msg.header.stamp = msg->header.stamp;
                        telemetry_msg.header.frame_id = tool_name;

                        telemetry_msg.pose.position.x = T_cad_to_cam.translation().x();
                        telemetry_msg.pose.position.y = T_cad_to_cam.translation().y();
                        telemetry_msg.pose.position.z = T_cad_to_cam.translation().z();

                        telemetry_msg.pose.orientation.x = q_tool.x();
                        telemetry_msg.pose.orientation.y = q_tool.y();
                        telemetry_msg.pose.orientation.z = q_tool.z();
                        telemetry_msg.pose.orientation.w = q_tool.w();

                        telemetry_msg.rms_error = rms_error;

                        telemetry_msg.mean_abs_error = scale_mae;

                        telemetry_pub->publish(telemetry_msg);

                        // 2. Camera Alignment Logic
                        if (!align_camera.empty()) {
                            Eigen::Isometry3d T_cam_to_cad = T_cad_to_cam.inverse();
    
                            if (align_camera == "direct") {
                                Eigen::Isometry3d T_cam_to_base = T_cam_to_cad;

                                // Broadcast Camera Base
                                geometry_msgs::msg::TransformStamped t_cam;
                                t_cam.header.stamp = msg->header.stamp;
                                t_cam.header.frame_id = "elfin_base_link";
                                t_cam.child_frame_id = "aimooe_camera_link";
        
                                t_cam.transform.translation.x = T_cam_to_base.translation().x();
                                t_cam.transform.translation.y = T_cam_to_base.translation().y();
                                t_cam.transform.translation.z = T_cam_to_base.translation().z();
        
                                Eigen::Quaterniond q_cam(T_cam_to_base.linear());
                                t_cam.transform.rotation.x = q_cam.x();
                                t_cam.transform.rotation.y = q_cam.y();
                                t_cam.transform.rotation.z = q_cam.z();
                                t_cam.transform.rotation.w = q_cam.w();
                                
                                tf_broadcaster->sendTransform(t_cam);
    
                            } else if (align_camera == "pivot") {
                                if (is_camera_locked) {
                                    check_lock(T_cad_to_cam, msg->header.stamp, valid_cam_vec.size());
                                } else {
                                    try {
                                        // Match the TF lookup to the exact camera timestamp
                                        geometry_msgs::msg::TransformStamped tf_msg = tf_buffer->lookupTransform(
                                            "elfin_base_link", "marker_holder_link", msg->header.stamp, rclcpp::Duration::from_seconds(0.1));
                                        
                                        // Convert ROS msg to Eigen
                                        Eigen::Isometry3d T_ee_to_base = tf2::transformToEigen(tf_msg);
                                        Eigen::Isometry3d T_cam_to_ee = T_cam_to_cad;

                                        // T_base<-camera = T_base<-ee * T_ee<-camera
                                        Eigen::Isometry3d T_cam_to_base = T_ee_to_base * T_cam_to_ee;
                                        
                                        // Accumulate transform
                                        // Translation
                                        cam_trans_sum += T_cam_to_base.translation();
                                        // Rotation
                                        Eigen::Quaterniond q_current(T_cam_to_base.linear());
                                        Eigen::Vector4d q_vec(q_current.x(), q_current.y(), q_current.z(), q_current.w());

                                        if (camera_sample_count > 0 && cam_quat_sum.dot(q_vec) < 0) {
                                            cam_quat_sum -= q_vec;
                                        } else {
                                            cam_quat_sum += q_vec;
                                        }
                                        
                                        camera_sample_count++;
                                        RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 500, 
                                        "[CALIBRATE CAMERA POSITION] Collecting data: %d/%d", camera_sample_count, MAX_SAMPLE_COUNT);

                                        // Fixed the transform after reaches number of samples
                                        if (camera_sample_count == MAX_SAMPLE_COUNT) {
                                            Eigen::Vector3d mean_t = cam_trans_sum / MAX_SAMPLE_COUNT;
                                            Eigen::Vector4d mean_q = cam_quat_sum / MAX_SAMPLE_COUNT;
                                            mean_q.normalize();

                                            static_cam_tf.header.stamp = this->get_clock()->now();
                                            static_cam_tf.header.frame_id = "elfin_base_link";
                                            static_cam_tf.child_frame_id = "aimooe_camera_link";
                                            static_cam_tf.transform.translation.x = mean_t.x();
                                            static_cam_tf.transform.translation.y = mean_t.y();
                                            static_cam_tf.transform.translation.z = mean_t.z();
                                            static_cam_tf.transform.rotation.x = mean_q[0];
                                            static_cam_tf.transform.rotation.y = mean_q[1];
                                            static_cam_tf.transform.rotation.z = mean_q[2];
                                            static_cam_tf.transform.rotation.w = mean_q[3];

                                            T_base_cam_locked = tf2::transformToEigen(static_cam_tf);
                                            is_camera_locked = true;
                                            tf_static_broadcaster->sendTransform(static_cam_tf);
                                            lock_check.on_locked(steady_now_s());
                                            publish_lock_status();

                                            RCLCPP_INFO(this->get_logger(), "=== CAMERA TRANSFORM LOCKED TO ROBOT BASE ===");
                                            RCLCPP_INFO(this->get_logger(), "Do not move any of camera or robot base");
                                        }

                                    } catch (const tf2::TransformException & ex) {
                                        RCLCPP_DEBUG(this->get_logger(), "Pivot TF Lookup failed: %s", ex.what());
                                        return;
                                    }
                                }
                            }
                        }
                    } else {
                        RCLCPP_DEBUG(this->get_logger(), "Tracking skipped. RMS Error too high: %.4f m", rms_error);
                    }
                }
            }
        }
    }
};

} // namespace spine_camera_lock

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<spine_camera_lock::RigidBodyAligner>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}