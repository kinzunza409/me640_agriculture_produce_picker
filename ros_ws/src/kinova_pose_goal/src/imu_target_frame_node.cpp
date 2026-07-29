#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <memory>
#include <stdexcept>
#include <string>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <geometry_msgs/msg/vector3_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <std_srvs/srv/set_bool.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Vector3.h>
#include <tf2/exceptions.hpp>
#include <tf2/time.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_ros/buffer.hpp>
#include <tf2_ros/transform_broadcaster.hpp>
#include <tf2_ros/transform_listener.hpp>

#include "kinova_pose_goal/imu_compensation.hpp"

namespace kinova_pose_goal
{

using SteadyClock = std::chrono::steady_clock;

bool finite_quaternion(const geometry_msgs::msg::Quaternion & q)
{
  return std::isfinite(q.x) && std::isfinite(q.y) && std::isfinite(q.z) &&
         std::isfinite(q.w);
}

bool finite_acceleration(const geometry_msgs::msg::Vector3 & acceleration)
{
  return std::isfinite(acceleration.x) && std::isfinite(acceleration.y) &&
         std::isfinite(acceleration.z);
}

class ImuTargetFrameNode : public rclcpp::Node
{
public:
  ImuTargetFrameNode()
  : Node("imu_target_frame")
  {
    imu_topic_ = declare_parameter<std::string>("imu_topic", "/imu/data");
    base_frame_ = declare_parameter<std::string>("base_frame", "base_link");
    target_frame_ = declare_parameter<std::string>(
      "target_frame", "stabilized_target_frame");
    ee_frame_ = declare_parameter<std::string>("ee_frame", "end_effector_link");
    target_topic_ = declare_parameter<std::string>("target_topic", "/kinova/target_pose");
    diagnostic_topic_ = declare_parameter<std::string>(
      "diagnostic_topic", "/kinova/target_frame_compensation");
    measured_tilt_topic_ = declare_parameter<std::string>(
      "measured_tilt_topic", "/kinova/measured_chassis_tilt");
    calibration_samples_ = std::max<int64_t>(
      10, declare_parameter<int64_t>("calibration_samples", 60));
    filter_time_constant_ = std::max(
      0.0, declare_parameter<double>("filter_time_constant", 0.20));
    max_tilt_rate_ = std::max(0.01, declare_parameter<double>("max_tilt_rate", 0.8));
    max_abs_tilt_ = std::max(0.01, declare_parameter<double>("max_abs_tilt", 0.45));
    max_input_jump_ = std::max(0.01, declare_parameter<double>("max_input_jump", 0.25));
    imu_timeout_ = std::max(0.05, declare_parameter<double>("imu_timeout", 0.25));
    tf_timeout_ = std::max(0.0, declare_parameter<double>("tf_timeout", 0.10));
    target_x_ = declare_parameter<double>("target_x", 0.0);
    target_y_ = declare_parameter<double>("target_y", 0.0);
    target_z_ = declare_parameter<double>("target_z", 0.0);
    heave_enabled_ = declare_parameter<bool>("enable_heave_compensation", false);

    HeaveParameters heave_parameters;
    heave_parameters.acceleration_deadband = std::max(
      0.0, declare_parameter<double>("heave_acceleration_deadband", 0.15));
    heave_parameters.velocity_decay_time_constant = std::max(
      0.01, declare_parameter<double>("heave_velocity_decay_time_constant", 0.50));
    heave_parameters.position_decay_time_constant = std::max(
      0.01, declare_parameter<double>("heave_position_decay_time_constant", 1.50));
    heave_parameters.max_velocity = std::max(
      0.001, declare_parameter<double>("max_heave_velocity", 0.10));
    heave_parameters.max_position = std::max(
      0.001, declare_parameter<double>("max_abs_heave", 0.02));
    heave_parameters.max_output_rate = std::max(
      0.001, declare_parameter<double>("max_heave_output_rate", 0.05));
    heave_estimator_ = HeaveEstimator(heave_parameters);

    if (base_frame_.empty() || target_frame_.empty() || ee_frame_.empty() ||
      base_frame_ == target_frame_)
    {
      throw std::runtime_error("base_frame, target_frame and ee_frame must be valid names");
    }

    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_);
    broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

    target_publisher_ = create_publisher<geometry_msgs::msg::PoseStamped>(
      target_topic_, rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local());
    diagnostic_publisher_ = create_publisher<geometry_msgs::msg::Vector3Stamped>(
      diagnostic_topic_, rclcpp::SystemDefaultsQoS());
    measured_tilt_publisher_ = create_publisher<geometry_msgs::msg::Vector3Stamped>(
      measured_tilt_topic_, rclcpp::SystemDefaultsQoS());
    imu_subscription_ = create_subscription<sensor_msgs::msg::Imu>(
      imu_topic_, rclcpp::SensorDataQoS(),
      std::bind(&ImuTargetFrameNode::imu_callback, this, std::placeholders::_1));
    recalibrate_service_ = create_service<std_srvs::srv::Trigger>(
      "~/recalibrate",
      std::bind(
        &ImuTargetFrameNode::recalibrate_callback, this, std::placeholders::_1,
        std::placeholders::_2));
    capture_service_ = create_service<std_srvs::srv::Trigger>(
      "~/capture_current_target",
      std::bind(
        &ImuTargetFrameNode::capture_callback, this, std::placeholders::_1,
        std::placeholders::_2));
    heave_service_ = create_service<std_srvs::srv::SetBool>(
      "~/set_heave_enabled",
      std::bind(
        &ImuTargetFrameNode::heave_callback, this, std::placeholders::_1,
        std::placeholders::_2));
    watchdog_timer_ = create_wall_timer(
      std::chrono::milliseconds(100), std::bind(&ImuTargetFrameNode::watchdog, this));

    reset_calibration();
    RCLCPP_INFO(
      get_logger(),
      "Calibrating '%s' from '%s' for %ld samples; Roll/Pitch enabled, Z=%s",
      target_frame_.c_str(), imu_topic_.c_str(), static_cast<long>(calibration_samples_),
      heave_enabled_ ? "enabled" : "disabled");
  }

private:
  void reset_calibration()
  {
    calibrated_ = false;
    calibration_count_ = 0;
    roll_sin_sum_ = 0.0;
    roll_cos_sum_ = 0.0;
    pitch_sin_sum_ = 0.0;
    pitch_cos_sum_ = 0.0;
    filtered_roll_delta_ = 0.0;
    filtered_pitch_delta_ = 0.0;
    previous_roll_delta_ = 0.0;
    previous_pitch_delta_ = 0.0;
    filter_initialized_ = false;
    stale_reported_ = false;
    have_published_tf_ = false;
    have_valid_imu_ = false;
    world_acceleration_z_sum_ = 0.0;
    heave_estimator_.reset();
    last_filter_time_ = SteadyClock::now();
    start_time_ = last_filter_time_;
  }

  void recalibrate_callback(
    const std_srvs::srv::Trigger::Request::SharedPtr,
    std_srvs::srv::Trigger::Response::SharedPtr response)
  {
    reset_calibration();
    response->success = true;
    response->message = "target frame calibration restarted; keep Husky stationary and level";
    RCLCPP_WARN(get_logger(), "%s", response->message.c_str());
  }

  void heave_callback(
    const std_srvs::srv::SetBool::Request::SharedPtr request,
    std_srvs::srv::SetBool::Response::SharedPtr response)
  {
    heave_enabled_ = request->data;
    heave_estimator_.reset();
    response->success = true;
    response->message = heave_enabled_ ?
      "bounded Z compensation enabled" : "Z compensation disabled and reset";
    RCLCPP_WARN(get_logger(), "%s", response->message.c_str());
  }

  bool output_is_fresh() const
  {
    if (!calibrated_ || !have_published_tf_) {
      return false;
    }
    const double age = std::chrono::duration<double>(
      SteadyClock::now() - last_published_tf_time_).count();
    return age <= imu_timeout_;
  }

  void capture_callback(
    const std_srvs::srv::Trigger::Request::SharedPtr,
    std_srvs::srv::Trigger::Response::SharedPtr response)
  {
    if (!output_is_fresh()) {
      response->success = false;
      response->message = "target frame is not calibrated and fresh";
      return;
    }

    geometry_msgs::msg::TransformStamped target_to_ee;
    try {
      target_to_ee = tf_buffer_->lookupTransform(
        target_frame_, ee_frame_, tf2::TimePointZero,
        tf2::durationFromSec(tf_timeout_));
    } catch (const tf2::TransformException & error) {
      response->success = false;
      response->message = std::string("cannot capture current end effector: ") + error.what();
      RCLCPP_ERROR(get_logger(), "%s", response->message.c_str());
      return;
    }

    geometry_msgs::msg::PoseStamped target;
    target.header.stamp = now();
    target.header.frame_id = target_frame_;
    target.pose.position.x = target_to_ee.transform.translation.x;
    target.pose.position.y = target_to_ee.transform.translation.y;
    target.pose.position.z = target_to_ee.transform.translation.z;
    target.pose.orientation = target_to_ee.transform.rotation;
    target_publisher_->publish(target);

    response->success = true;
    response->message = "published one current end-effector pose in target_frame";
    RCLCPP_INFO(
      get_logger(), "Captured '%s' in '%s' and published one target on '%s'",
      ee_frame_.c_str(), target_frame_.c_str(), target_topic_.c_str());
  }

  void imu_callback(const sensor_msgs::msg::Imu::SharedPtr message)
  {
    if (message->header.frame_id.empty() || !finite_quaternion(message->orientation)) {
      RCLCPP_ERROR_THROTTLE(
        get_logger(), *get_clock(), 2000, "Rejected IMU sample with invalid frame/quaternion");
      return;
    }

    tf2::Quaternion q_world_sensor;
    tf2::fromMsg(message->orientation, q_world_sensor);
    const double norm = q_world_sensor.length();
    if (!std::isfinite(norm) || norm < 1.0e-6) {
      RCLCPP_ERROR_THROTTLE(
        get_logger(), *get_clock(), 2000, "Rejected zero-length IMU orientation");
      return;
    }
    q_world_sensor.normalize();

    geometry_msgs::msg::TransformStamped base_to_sensor;
    try {
      base_to_sensor = tf_buffer_->lookupTransform(
        base_frame_, message->header.frame_id, tf2::TimePointZero,
        tf2::durationFromSec(tf_timeout_));
    } catch (const tf2::TransformException & error) {
      RCLCPP_ERROR_THROTTLE(
        get_logger(), *get_clock(), 2000, "Waiting for %s -> %s TF: %s",
        base_frame_.c_str(), message->header.frame_id.c_str(), error.what());
      return;
    }

    tf2::Quaternion q_base_sensor;
    tf2::fromMsg(base_to_sensor.transform.rotation, q_base_sensor);
    q_base_sensor.normalize();
    const tf2::Quaternion q_world_base = world_from_base_orientation(
      q_world_sensor, q_base_sensor);

    double roll = 0.0;
    double pitch = 0.0;
    double yaw = 0.0;
    tf2::Matrix3x3(q_world_base).getRPY(roll, pitch, yaw);
    if (!std::isfinite(roll) || !std::isfinite(pitch) || !std::isfinite(yaw)) {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 2000, "Rejected non-finite IMU RPY");
      return;
    }

    if (!finite_acceleration(message->linear_acceleration)) {
      RCLCPP_ERROR_THROTTLE(
        get_logger(), *get_clock(), 2000, "Rejected non-finite IMU acceleration");
      return;
    }
    const tf2::Vector3 acceleration_sensor(
      message->linear_acceleration.x, message->linear_acceleration.y,
      message->linear_acceleration.z);
    const tf2::Vector3 acceleration_world = tf2::quatRotate(
      q_world_sensor, acceleration_sensor);
    have_valid_imu_ = true;
    last_valid_imu_time_ = SteadyClock::now();
    stale_reported_ = false;

    if (!calibrated_) {
      roll_sin_sum_ += std::sin(roll);
      roll_cos_sum_ += std::cos(roll);
      pitch_sin_sum_ += std::sin(pitch);
      pitch_cos_sum_ += std::cos(pitch);
      world_acceleration_z_sum_ += acceleration_world.z();
      ++calibration_count_;
      if (calibration_count_ < calibration_samples_) {
        return;
      }
      baseline_roll_ = std::atan2(roll_sin_sum_, roll_cos_sum_);
      baseline_pitch_ = std::atan2(pitch_sin_sum_, pitch_cos_sum_);
      baseline_world_acceleration_z_ = world_acceleration_z_sum_ / calibration_count_;
      calibrated_ = true;
      filter_initialized_ = false;
      heave_estimator_.reset();
      last_filter_time_ = SteadyClock::now();
      RCLCPP_INFO(
        get_logger(),
        "Calibration complete: roll=%.4f pitch=%.4f rad world_accel_z=%.4f m/s^2",
        baseline_roll_, baseline_pitch_, baseline_world_acceleration_z_);
    }

    const double roll_delta = angle_delta(roll, baseline_roll_);
    const double pitch_delta = angle_delta(pitch, baseline_pitch_);
    if (std::abs(roll_delta) > max_abs_tilt_ || std::abs(pitch_delta) > max_abs_tilt_) {
      RCLCPP_ERROR_THROTTLE(
        get_logger(), *get_clock(), 1000,
        "Tilt outside safe range: roll=%.3f pitch=%.3f rad; target TF not updated",
        roll_delta, pitch_delta);
      return;
    }

    const auto current_time = SteadyClock::now();
    double dt = std::chrono::duration<double>(current_time - last_filter_time_).count();
    last_filter_time_ = current_time;
    dt = std::clamp(dt, 1.0e-3, 0.1);

    if (filter_initialized_ &&
      (std::abs(angle_delta(roll_delta, previous_roll_delta_)) > max_input_jump_ ||
      std::abs(angle_delta(pitch_delta, previous_pitch_delta_)) > max_input_jump_))
    {
      RCLCPP_ERROR_THROTTLE(
        get_logger(), *get_clock(), 1000,
        "Rejected IMU tilt discontinuity: roll=%.3f pitch=%.3f rad",
        roll_delta, pitch_delta);
      return;
    }
    previous_roll_delta_ = roll_delta;
    previous_pitch_delta_ = pitch_delta;

    const double alpha = filter_time_constant_ <= 0.0 ?
      1.0 : dt / (filter_time_constant_ + dt);
    const double desired_roll = filtered_roll_delta_ +
      alpha * (roll_delta - filtered_roll_delta_);
    const double desired_pitch = filtered_pitch_delta_ +
      alpha * (pitch_delta - filtered_pitch_delta_);
    const double maximum_step = max_tilt_rate_ * dt;
    filtered_roll_delta_ = limit_step(filtered_roll_delta_, desired_roll, maximum_step);
    filtered_pitch_delta_ = limit_step(filtered_pitch_delta_, desired_pitch, maximum_step);
    filter_initialized_ = true;

    tf2::Quaternion q_world_base_filtered;
    q_world_base_filtered.setRPY(
      baseline_roll_ + filtered_roll_delta_, filtered_pitch_delta_ + baseline_pitch_, yaw);
    const tf2::Quaternion q_base_target = base_to_level_target_orientation(
      baseline_roll_, baseline_pitch_, yaw, filtered_roll_delta_, filtered_pitch_delta_);
    const double heave = heave_estimator_.update(
      acceleration_world.z() - baseline_world_acceleration_z_, dt, heave_enabled_);
    const tf2::Vector3 compensation = base_vertical_compensation(q_world_base_filtered, heave);

    geometry_msgs::msg::TransformStamped transform;
    transform.header.stamp = now();
    transform.header.frame_id = base_frame_;
    transform.child_frame_id = target_frame_;
    transform.transform.translation.x = target_x_ + compensation.x();
    transform.transform.translation.y = target_y_ + compensation.y();
    transform.transform.translation.z = target_z_ + compensation.z();
    transform.transform.rotation = tf2::toMsg(q_base_target);
    broadcaster_->sendTransform(transform);

    double correction_roll = 0.0;
    double correction_pitch = 0.0;
    double correction_yaw = 0.0;
    tf2::Matrix3x3(q_base_target).getRPY(
      correction_roll, correction_pitch, correction_yaw);
    geometry_msgs::msg::Vector3Stamped diagnostic;
    diagnostic.header = transform.header;
    diagnostic.vector.x = correction_roll;
    diagnostic.vector.y = correction_pitch;
    diagnostic.vector.z = -heave;
    diagnostic_publisher_->publish(diagnostic);

    geometry_msgs::msg::Vector3Stamped measured_tilt;
    measured_tilt.header = transform.header;
    measured_tilt.vector.x = filtered_roll_delta_;
    measured_tilt.vector.y = filtered_pitch_delta_;
    measured_tilt.vector.z = yaw;
    measured_tilt_publisher_->publish(measured_tilt);

    have_published_tf_ = true;
    stale_reported_ = false;
    last_published_tf_time_ = SteadyClock::now();
  }

  void watchdog()
  {
    const auto reference_time = have_published_tf_ ?
      last_published_tf_time_ : (have_valid_imu_ ? last_valid_imu_time_ : start_time_);
    const double age = std::chrono::duration<double>(
      SteadyClock::now() - reference_time).count();
    if (age > imu_timeout_ && !stale_reported_) {
      stale_reported_ = true;
      RCLCPP_ERROR(
        get_logger(), "No accepted IMU output for %.3f s; target TF is not being updated", age);
    }
  }

  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::unique_ptr<tf2_ros::TransformListener> tf_listener_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> broadcaster_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_subscription_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr target_publisher_;
  rclcpp::Publisher<geometry_msgs::msg::Vector3Stamped>::SharedPtr diagnostic_publisher_;
  rclcpp::Publisher<geometry_msgs::msg::Vector3Stamped>::SharedPtr measured_tilt_publisher_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr recalibrate_service_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr capture_service_;
  rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr heave_service_;
  rclcpp::TimerBase::SharedPtr watchdog_timer_;

  std::string imu_topic_;
  std::string base_frame_;
  std::string target_frame_;
  std::string ee_frame_;
  std::string target_topic_;
  std::string diagnostic_topic_;
  std::string measured_tilt_topic_;
  int64_t calibration_samples_;
  int calibration_count_{0};
  double filter_time_constant_;
  double max_tilt_rate_;
  double max_abs_tilt_;
  double max_input_jump_;
  double imu_timeout_;
  double tf_timeout_;
  double target_x_;
  double target_y_;
  double target_z_;
  double roll_sin_sum_{0.0};
  double roll_cos_sum_{0.0};
  double pitch_sin_sum_{0.0};
  double pitch_cos_sum_{0.0};
  double baseline_roll_{0.0};
  double baseline_pitch_{0.0};
  double world_acceleration_z_sum_{0.0};
  double baseline_world_acceleration_z_{0.0};
  double filtered_roll_delta_{0.0};
  double filtered_pitch_delta_{0.0};
  double previous_roll_delta_{0.0};
  double previous_pitch_delta_{0.0};
  HeaveEstimator heave_estimator_;
  bool heave_enabled_{false};
  bool calibrated_{false};
  bool filter_initialized_{false};
  bool have_published_tf_{false};
  bool have_valid_imu_{false};
  bool stale_reported_{false};
  SteadyClock::time_point start_time_;
  SteadyClock::time_point last_filter_time_;
  SteadyClock::time_point last_valid_imu_time_;
  SteadyClock::time_point last_published_tf_time_;
};

}  // namespace kinova_pose_goal

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<kinova_pose_goal::ImuTargetFrameNode>());
  } catch (const std::exception & error) {
    RCLCPP_FATAL(rclcpp::get_logger("imu_target_frame"), "%s", error.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
