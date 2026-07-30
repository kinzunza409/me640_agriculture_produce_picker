#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <functional>
#include <filesystem>
#include <limits>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <vector>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <moveit_msgs/msg/servo_status.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_srvs/srv/set_bool.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <tf2/exceptions.hpp>
#include <tf2/time.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_ros/buffer.hpp>
#include <tf2_ros/transform_listener.hpp>

#include "kinova_pose_goal/pose_conversion.hpp"

namespace kinova_pose_goal
{

using SteadyClock = std::chrono::steady_clock;

bool finite(double value)
{
  return std::isfinite(value);
}

std::string normalized_frame(std::string frame)
{
  const auto first = frame.find_first_not_of(" /\t\r\n");
  if (first == std::string::npos) {
    return "";
  }
  const auto last = frame.find_last_not_of(" \t\r\n");
  return frame.substr(first, last - first + 1);
}

double seconds_since(const SteadyClock::time_point & time)
{
  return std::chrono::duration<double>(SteadyClock::now() - time).count();
}

double translation_jump(
  const geometry_msgs::msg::TransformStamped & previous,
  const geometry_msgs::msg::TransformStamped & current)
{
  const double dx = current.transform.translation.x - previous.transform.translation.x;
  const double dy = current.transform.translation.y - previous.transform.translation.y;
  const double dz = current.transform.translation.z - previous.transform.translation.z;
  return std::sqrt(dx * dx + dy * dy + dz * dz);
}

double rotation_jump(
  const geometry_msgs::msg::TransformStamped & previous,
  const geometry_msgs::msg::TransformStamped & current)
{
  const auto & a = previous.transform.rotation;
  const auto & b = current.transform.rotation;
  const double a_norm = std::sqrt(a.x * a.x + a.y * a.y + a.z * a.z + a.w * a.w);
  const double b_norm = std::sqrt(b.x * b.x + b.y * b.y + b.z * b.z + b.w * b.w);
  if (a_norm < 1.0e-12 || b_norm < 1.0e-12) {
    return std::numeric_limits<double>::infinity();
  }
  const double dot = std::abs(
    (a.x * b.x + a.y * b.y + a.z * b.z + a.w * b.w) / (a_norm * b_norm));
  return 2.0 * std::acos(std::clamp(dot, 0.0, 1.0));
}

double pose_translation_distance(
  const geometry_msgs::msg::Pose & a,
  const geometry_msgs::msg::Pose & b)
{
  const double dx = a.position.x - b.position.x;
  const double dy = a.position.y - b.position.y;
  const double dz = a.position.z - b.position.z;
  return std::sqrt(dx * dx + dy * dy + dz * dz);
}

double pose_rotation_distance(
  const geometry_msgs::msg::Pose & a,
  const geometry_msgs::msg::Pose & b)
{
  const auto & qa = a.orientation;
  const auto & qb = b.orientation;
  const double a_norm = std::sqrt(
    qa.x * qa.x + qa.y * qa.y + qa.z * qa.z + qa.w * qa.w);
  const double b_norm = std::sqrt(
    qb.x * qb.x + qb.y * qb.y + qb.z * qb.z + qb.w * qb.w);
  if (a_norm < 1.0e-12 || b_norm < 1.0e-12) {
    return std::numeric_limits<double>::infinity();
  }
  const double dot = std::abs(
    (qa.x * qb.x + qa.y * qb.y + qa.z * qb.z + qa.w * qb.w) /
    (a_norm * b_norm));
  return 2.0 * std::acos(std::clamp(dot, 0.0, 1.0));
}

bool finite_transform(const geometry_msgs::msg::TransformStamped & transform)
{
  const auto & t = transform.transform.translation;
  const auto & q = transform.transform.rotation;
  return finite(t.x) && finite(t.y) && finite(t.z) && finite(q.x) && finite(q.y) &&
         finite(q.z) && finite(q.w);
}

class PoseTrackingNode : public rclcpp::Node
{
public:
  PoseTrackingNode()
  : Node("kinova_pose_tracker")
  {
    target_topic_ = declare_parameter<std::string>("target_topic", "/kinova/target_pose");
    pose_command_topic_ = declare_parameter<std::string>(
      "pose_command_topic", "/servo_node/pose_target_cmds");
    preview_topic_ = declare_parameter<std::string>(
      "preview_topic", "/kinova/pose_tracking_preview");
    joint_state_topic_ = declare_parameter<std::string>("joint_state_topic", "/joint_states");
    servo_status_topic_ = declare_parameter<std::string>(
      "servo_status_topic", "/servo_node/status");
    servo_pause_service_ = declare_parameter<std::string>(
      "servo_pause_service", "/servo_node/pause_servo");
    planning_frame_ = normalized_frame(
      declare_parameter<std::string>("planning_frame", "base_link"));
    motion_reference_frame_ = normalized_frame(
      declare_parameter<std::string>("motion_reference_frame", planning_frame_));
    tracked_frame_ = normalized_frame(
      declare_parameter<std::string>("tracked_frame", "end_effector_link"));
    servo_command_frame_ = normalized_frame(
      declare_parameter<std::string>("servo_command_frame", "end_effector_link"));

    republish_rate_ = std::max(
      1.0, declare_parameter<double>("target_republish_rate", 50.0));
    tf_timeout_ = std::max(0.0, declare_parameter<double>("tf_timeout", 0.2));
    max_translation_jump_ = std::max(
      0.0, declare_parameter<double>("max_translation_jump", 0.02));
    max_rotation_jump_ = std::max(
      0.0, declare_parameter<double>("max_rotation_jump", 0.05));
    transform_filter_time_constant_ = std::max(
      0.0, declare_parameter<double>("transform_filter_time_constant", 0.20));
    max_filtered_translation_rate_ = std::max(
      0.0, declare_parameter<double>("max_filtered_translation_rate", 0.12));
    max_filtered_rotation_rate_ = std::max(
      0.0, declare_parameter<double>("max_filtered_rotation_rate", 0.8));
    command_position_deadband_ = std::max(
      0.0, declare_parameter<double>("command_position_deadband", 0.003));
    command_rotation_deadband_ = std::max(
      0.0, declare_parameter<double>("command_rotation_deadband", 0.007));
    capture_target_frame_ = normalized_frame(
      declare_parameter<std::string>("capture_target_frame", "target_frame"));
    valid_samples_to_recover_ = std::max<int64_t>(
      1, declare_parameter<int64_t>("valid_samples_to_recover", 5));
    joint_state_timeout_ = std::max(
      0.0, declare_parameter<double>("joint_state_timeout", 0.5));
    servo_status_timeout_ = std::max(
      0.0, declare_parameter<double>("servo_status_timeout", 0.5));
    servo_status_grace_period_ = std::max(
      0.0, declare_parameter<double>("servo_status_grace_period", 1.0));
    servo_pause_delay_ = std::max(
      0.0, declare_parameter<double>("servo_pause_delay", 0.3));
    enable_guard_joints_ = declare_parameter<std::vector<std::string>>(
      "enable_guard_joints", {"joint_2", "joint_4", "joint_6"});
    enable_guard_lower_bounds_ = declare_parameter<std::vector<double>>(
      "enable_guard_lower_bounds", {-2.04, -2.35, -1.89});
    enable_guard_upper_bounds_ = declare_parameter<std::vector<double>>(
      "enable_guard_upper_bounds", {2.04, 2.35, 1.89});
    max_initial_translation_error_ = std::max(
      0.0, declare_parameter<double>("max_initial_translation_error", 0.01));
    max_initial_rotation_error_ = std::max(
      0.0, declare_parameter<double>("max_initial_rotation_error", 0.035));
    require_recording_marker_ = declare_parameter<bool>("require_recording_marker", false);
    recording_ready_file_ = declare_parameter<std::string>(
      "recording_ready_file", "/tmp/kinova_rosbag_ready");

    if (planning_frame_.empty() || motion_reference_frame_.empty() || tracked_frame_.empty() ||
      servo_command_frame_.empty() || capture_target_frame_.empty())
    {
      throw std::runtime_error(
              "planning_frame, motion_reference_frame, tracked_frame, servo_command_frame, "
              "and capture_target_frame must not be empty");
    }
    if (enable_guard_joints_.size() != enable_guard_lower_bounds_.size() ||
      enable_guard_joints_.size() != enable_guard_upper_bounds_.size())
    {
      throw std::runtime_error("enable guard joint and bound arrays must have equal lengths");
    }
    for (std::size_t index = 0; index < enable_guard_joints_.size(); ++index) {
      if (enable_guard_joints_[index].empty() ||
        !finite(enable_guard_lower_bounds_[index]) ||
        !finite(enable_guard_upper_bounds_[index]) ||
        enable_guard_lower_bounds_[index] >= enable_guard_upper_bounds_[index])
      {
        throw std::runtime_error("enable guard joints and bounds must be valid");
      }
    }

    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_);

    pose_publisher_ = create_publisher<geometry_msgs::msg::PoseStamped>(
      pose_command_topic_, rclcpp::SystemDefaultsQoS());
    preview_publisher_ = create_publisher<geometry_msgs::msg::PoseStamped>(
      preview_topic_, rclcpp::SystemDefaultsQoS());
    captured_target_publisher_ = create_publisher<geometry_msgs::msg::PoseStamped>(
      target_topic_, rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local());
    target_subscription_ = create_subscription<geometry_msgs::msg::PoseStamped>(
      target_topic_, rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local(),
      std::bind(&PoseTrackingNode::target_callback, this, std::placeholders::_1));
    joint_state_subscription_ = create_subscription<sensor_msgs::msg::JointState>(
      joint_state_topic_, rclcpp::SensorDataQoS(),
      std::bind(&PoseTrackingNode::joint_state_callback, this, std::placeholders::_1));
    servo_status_subscription_ = create_subscription<moveit_msgs::msg::ServoStatus>(
      servo_status_topic_, rclcpp::SystemDefaultsQoS(),
      std::bind(&PoseTrackingNode::servo_status_callback, this, std::placeholders::_1));
    pause_client_ = create_client<std_srvs::srv::SetBool>(servo_pause_service_);
    enable_service_ = create_service<std_srvs::srv::SetBool>(
      "~/set_enabled",
      std::bind(
        &PoseTrackingNode::enable_callback, this, std::placeholders::_1,
        std::placeholders::_2));
    capture_service_ = create_service<std_srvs::srv::Trigger>(
      "~/capture_current_pose",
      std::bind(
        &PoseTrackingNode::capture_current_pose_callback, this,
        std::placeholders::_1, std::placeholders::_2));

    timer_ = create_wall_timer(
      std::chrono::duration<double>(1.0 / republish_rate_),
      std::bind(&PoseTrackingNode::control_step, this));

    RCLCPP_INFO(
      get_logger(),
      "Target keeper ready: '%s' -> '%s' at %.1f Hz; desired frame '%s' is converted "
      "to Servo tip '%s' in planning frame '%s'; motion reference '%s'; enabled=false",
      target_topic_.c_str(), pose_command_topic_.c_str(), republish_rate_,
      tracked_frame_.c_str(), servo_command_frame_.c_str(), planning_frame_.c_str(),
      motion_reference_frame_.c_str());
  }

private:
  void target_callback(const geometry_msgs::msg::PoseStamped::SharedPtr message)
  {
    auto target = *message;
    target.header.frame_id = normalized_frame(target.header.frame_id);
    auto & p = target.pose.position;
    auto & q = target.pose.orientation;

    const bool values_are_finite = finite(p.x) && finite(p.y) && finite(p.z) &&
      finite(q.x) && finite(q.y) && finite(q.z) && finite(q.w);
    const double q_norm = std::sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w);
    if (target.header.frame_id.empty() || !values_are_finite || q_norm < 1.0e-9) {
      RCLCPP_ERROR(get_logger(), "Rejected invalid pose target");
      if (enabled_) {
        latch_fault("invalid PoseStamped received while tracking");
      }
      return;
    }

    q.x /= q_norm;
    q.y /= q_norm;
    q.z /= q_norm;
    q.w /= q_norm;

    if (enabled_ && target_.has_value() &&
      target_->header.frame_id != target.header.frame_id)
    {
      latch_fault(
        "target frame changed from '" + target_->header.frame_id + "' to '" +
        target.header.frame_id + "' while tracking");
    }

    target_ = target;
    last_raw_target_transform_.reset();
    last_target_transform_.reset();
    last_published_command_.reset();
    valid_tf_samples_ = 0;
    RCLCPP_INFO(
      get_logger(), "Stored target in frame '%s'", target.header.frame_id.c_str());
  }

  void capture_current_pose_callback(
    const std_srvs::srv::Trigger::Request::SharedPtr,
    std_srvs::srv::Trigger::Response::SharedPtr response)
  {
    if (enabled_) {
      response->success = false;
      response->message = "disable pose tracking before capturing a new target";
      return;
    }

    geometry_msgs::msg::TransformStamped motion_to_target;
    geometry_msgs::msg::TransformStamped planning_to_tracked;
    try {
      motion_to_target = tf_buffer_->lookupTransform(
        motion_reference_frame_, capture_target_frame_, tf2::TimePointZero,
        tf2::durationFromSec(std::min(tf_timeout_, 0.05)));
      planning_to_tracked = tf_buffer_->lookupTransform(
        planning_frame_, tracked_frame_, tf2::TimePointZero,
        tf2::durationFromSec(std::min(tf_timeout_, 0.05)));
    } catch (const tf2::TransformException & error) {
      response->success = false;
      response->message = std::string("capture TF unavailable: ") + error.what();
      return;
    }

    geometry_msgs::msg::Pose current_tracked_pose;
    current_tracked_pose.position.x = planning_to_tracked.transform.translation.x;
    current_tracked_pose.position.y = planning_to_tracked.transform.translation.y;
    current_tracked_pose.position.z = planning_to_tracked.transform.translation.z;
    current_tracked_pose.orientation = planning_to_tracked.transform.rotation;

    geometry_msgs::msg::PoseStamped target;
    target.header.stamp = now();
    target.header.frame_id = capture_target_frame_;
    target.pose = capture_pose_in_target_frame(
      motion_to_target.transform, current_tracked_pose);
    target_ = target;
    last_raw_target_transform_.reset();
    last_target_transform_.reset();
    last_published_command_.reset();
    valid_tf_samples_ = 0;
    captured_target_publisher_->publish(target);

    response->success = true;
    response->message = "captured current " + tracked_frame_ + " pose in " +
      capture_target_frame_ + " using motion reference " + motion_reference_frame_;
    RCLCPP_INFO(get_logger(), "%s", response->message.c_str());
  }

  void joint_state_callback(const sensor_msgs::msg::JointState::SharedPtr message)
  {
    if (!message->name.empty() && message->name.size() == message->position.size()) {
      joint_state_received_ = true;
      last_joint_state_receipt_ = SteadyClock::now();
      for (std::size_t index = 0; index < message->name.size(); ++index) {
        if (finite(message->position[index])) {
          joint_positions_[message->name[index]] = message->position[index];
        }
      }
    }
  }

  void servo_status_callback(const moveit_msgs::msg::ServoStatus::SharedPtr message)
  {
    servo_status_received_ = true;
    last_servo_status_receipt_ = SteadyClock::now();
    last_servo_status_code_ = message->code;
    last_servo_status_message_ = message->message;

    if (enabled_ && is_hard_servo_status(message->code)) {
      latch_fault("MoveIt Servo: " + message->message);
    } else if (enabled_ && message->code != moveit_msgs::msg::ServoStatus::NO_WARNING) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 1000, "MoveIt Servo: %s", message->message.c_str());
    }
  }

  void enable_callback(
    const std_srvs::srv::SetBool::Request::SharedPtr request,
    std_srvs::srv::SetBool::Response::SharedPtr response)
  {
    if (!request->data) {
      enabled_ = false;
      schedule_pause();
      response->success = true;
      response->message = "pose tracking disabled; smooth halt requested";
      RCLCPP_WARN(get_logger(), "%s", response->message.c_str());
      return;
    }

    if (enabled_) {
      response->success = true;
      response->message = "pose tracking already enabled";
      return;
    }
    if (!target_.has_value()) {
      reject_enable(response, "no valid pose target has been received");
      return;
    }
    if (!joint_state_is_fresh()) {
      reject_enable(response, "joint state is unavailable or stale");
      return;
    }
    for (std::size_t index = 0; index < enable_guard_joints_.size(); ++index) {
      const auto position = joint_positions_.find(enable_guard_joints_[index]);
      if (position == joint_positions_.end()) {
        reject_enable(
          response, "joint state does not contain enable guard joint '" +
          enable_guard_joints_[index] + "'");
        return;
      }
      if (position->second < enable_guard_lower_bounds_[index] ||
        position->second > enable_guard_upper_bounds_[index])
      {
        reject_enable(
          response, enable_guard_joints_[index] + "=" +
          std::to_string(position->second) +
          " rad is outside safe enable range [" +
          std::to_string(enable_guard_lower_bounds_[index]) + ", " +
          std::to_string(enable_guard_upper_bounds_[index]) + "] rad");
        return;
      }
    }
    if (require_recording_marker_ && !std::filesystem::exists(recording_ready_file_)) {
      reject_enable(
        response, "hardware test recording is not ready; missing '" +
        recording_ready_file_ + "'");
      return;
    }
    if (!pause_client_->service_is_ready() || pause_request_in_flight_) {
      reject_enable(response, "MoveIt Servo pause service is not ready");
      return;
    }
    if (!sample_target_transform(false)) {
      reject_enable(response, "target TF is invalid: " + last_tf_error_);
      return;
    }

    const int64_t required_samples = fault_latched_ ? valid_samples_to_recover_ : 1;
    if (valid_tf_samples_ < required_samples) {
      reject_enable(
        response, "waiting for " + std::to_string(required_samples - valid_tf_samples_) +
        " additional valid TF sample(s)");
      return;
    }

    std::string initial_error;
    if (!initial_target_error_is_safe(initial_error)) {
      reject_enable(response, initial_error);
      return;
    }

    if (fault_latched_) {
      RCLCPP_WARN(
        get_logger(), "Clearing latched fault after explicit enable: %s",
        fault_reason_.c_str());
    }
    fault_latched_ = false;
    fault_reason_.clear();
    pause_pending_ = false;
    // A paused Servo node does not publish status. Ignore any pre-fault status and
    // require a fresh sample after unpausing, within the configured grace period.
    servo_status_received_ = false;
    last_servo_status_message_.clear();
    enabled_ = true;
    enabled_at_ = SteadyClock::now();
    send_pause_request(false);

    response->success = true;
    response->message = "pose tracking enabled";
    RCLCPP_WARN(get_logger(), "%s", response->message.c_str());
  }

  void reject_enable(
    const std_srvs::srv::SetBool::Response::SharedPtr & response,
    const std::string & reason)
  {
    response->success = false;
    response->message = "cannot enable pose tracking: " + reason;
    RCLCPP_ERROR(get_logger(), "%s", response->message.c_str());
  }

  void control_step()
  {
    process_pending_pause();

    if (!target_.has_value()) {
      return;
    }
    if (!sample_target_transform(enabled_)) {
      return;
    }

    geometry_msgs::msg::PoseStamped desired_tracked_pose;
    try {
      tf2::doTransform(*target_, desired_tracked_pose, *last_target_transform_);
    } catch (const tf2::TransformException & error) {
      latch_fault(std::string("failed to transform target pose: ") + error.what());
      return;
    }

    geometry_msgs::msg::PoseStamped command;
    if (!convert_to_servo_tip_pose(desired_tracked_pose, command)) {
      return;
    }
    if (last_published_command_.has_value() &&
      pose_translation_distance(command.pose, last_published_command_->pose) <
      command_position_deadband_ &&
      pose_rotation_distance(command.pose, last_published_command_->pose) <
      command_rotation_deadband_)
    {
      command.pose = last_published_command_->pose;
    } else {
      last_published_command_ = command;
    }
    command.header.stamp = now();
    command.header.frame_id = planning_frame_;
    preview_publisher_->publish(command);

    if (!enabled_) {
      return;
    }
    if (!joint_state_is_fresh()) {
      latch_fault("joint state became unavailable or stale");
      return;
    }
    if (seconds_since(enabled_at_) > servo_status_grace_period_ &&
      (!servo_status_received_ || seconds_since(last_servo_status_receipt_) > servo_status_timeout_))
    {
      latch_fault("MoveIt Servo status became unavailable or stale");
      return;
    }
    if (servo_status_received_ && is_hard_servo_status(last_servo_status_code_)) {
      latch_fault("MoveIt Servo: " + last_servo_status_message_);
      return;
    }
    pose_publisher_->publish(command);
  }

  bool convert_to_servo_tip_pose(
    const geometry_msgs::msg::PoseStamped & desired_tracked_pose,
    geometry_msgs::msg::PoseStamped & command)
  {
    command = desired_tracked_pose;
    if (tracked_frame_ == servo_command_frame_) {
      return true;
    }

    geometry_msgs::msg::TransformStamped servo_to_tracked;
    try {
      servo_to_tracked = tf_buffer_->lookupTransform(
        servo_command_frame_, tracked_frame_, tf2::TimePointZero,
        tf2::durationFromSec(std::min(tf_timeout_, 0.02)));
    } catch (const tf2::TransformException & error) {
      latch_fault(
        "TF " + servo_command_frame_ + " <- " + tracked_frame_ +
        " unavailable for Servo-tip conversion: " + error.what());
      return false;
    }

    command.pose = servo_tip_pose_for_tracked_pose(
      desired_tracked_pose.pose, servo_to_tracked.transform);
    return true;
  }

  bool initial_target_error_is_safe(std::string & reason)
  {
    geometry_msgs::msg::PoseStamped desired_pose;
    try {
      tf2::doTransform(*target_, desired_pose, *last_target_transform_);
    } catch (const tf2::TransformException & error) {
      reason = std::string("failed to transform initial target pose: ") + error.what();
      return false;
    }

    geometry_msgs::msg::TransformStamped current_transform;
    try {
      current_transform = tf_buffer_->lookupTransform(
        planning_frame_, tracked_frame_, tf2::TimePointZero,
        tf2::durationFromSec(std::min(tf_timeout_, 0.02)));
    } catch (const tf2::TransformException & error) {
      reason = "current end-effector TF unavailable: " + std::string(error.what());
      return false;
    }

    const auto & desired_position = desired_pose.pose.position;
    const auto & current_position = current_transform.transform.translation;
    const double dx = desired_position.x - current_position.x;
    const double dy = desired_position.y - current_position.y;
    const double dz = desired_position.z - current_position.z;
    const double translation_error = std::sqrt(dx * dx + dy * dy + dz * dz);

    const auto & desired_q = desired_pose.pose.orientation;
    const auto & current_q = current_transform.transform.rotation;
    const double desired_norm = std::sqrt(
      desired_q.x * desired_q.x + desired_q.y * desired_q.y +
      desired_q.z * desired_q.z + desired_q.w * desired_q.w);
    const double current_norm = std::sqrt(
      current_q.x * current_q.x + current_q.y * current_q.y +
      current_q.z * current_q.z + current_q.w * current_q.w);
    if (desired_norm < 1.0e-12 || current_norm < 1.0e-12) {
      reason = "initial target or end-effector orientation is invalid";
      return false;
    }
    const double dot = std::abs(
      (desired_q.x * current_q.x + desired_q.y * current_q.y +
      desired_q.z * current_q.z + desired_q.w * current_q.w) /
      (desired_norm * current_norm));
    const double rotation_error = 2.0 * std::acos(std::clamp(dot, 0.0, 1.0));

    if (translation_error > max_initial_translation_error_ ||
      rotation_error > max_initial_rotation_error_)
    {
      reason = "initial target error is too large: translation=" +
        std::to_string(translation_error) + " m (limit " +
        std::to_string(max_initial_translation_error_) + "), rotation=" +
        std::to_string(rotation_error) + " rad (limit " +
        std::to_string(max_initial_rotation_error_) + "); recapture at rest";
      return false;
    }
    return true;
  }

  bool sample_target_transform(bool fault_on_failure)
  {
    geometry_msgs::msg::TransformStamped transform;
    const std::string & target_frame = target_->header.frame_id;

    if (target_frame == motion_reference_frame_) {
      transform.header.stamp = now();
      transform.header.frame_id = motion_reference_frame_;
      transform.child_frame_id = target_frame;
      transform.transform.rotation.w = 1.0;
    } else {
      try {
        transform = tf_buffer_->lookupTransform(
          motion_reference_frame_, target_frame, tf2::TimePointZero,
          tf2::durationFromSec(std::min(tf_timeout_, 0.02)));
      } catch (const tf2::TransformException & error) {
        return handle_invalid_tf(
          "TF " + planning_frame_ + " <- " + target_frame + " unavailable: " + error.what(),
          fault_on_failure);
      }
    }

    if (!finite_transform(transform)) {
      return handle_invalid_tf("target transform contains NaN/Inf", fault_on_failure);
    }

    const bool has_timestamp =
      transform.header.stamp.sec != 0 || transform.header.stamp.nanosec != 0;
    const rclcpp::Time current_time = now();
    // ROS time zero means the simulation clock has not been initialized yet.
    if (has_timestamp && current_time.nanoseconds() != 0) {
      const rclcpp::Time stamp(transform.header.stamp, get_clock()->get_clock_type());
      const double age = (current_time - stamp).seconds();
      if (age < -0.05 || age > tf_timeout_) {
        return handle_invalid_tf(
          "target TF age " + std::to_string(age) + " s exceeds limit " +
          std::to_string(tf_timeout_) + " s", fault_on_failure);
      }
    }

    if (last_raw_target_transform_.has_value()) {
      const double linear_jump = translation_jump(*last_raw_target_transform_, transform);
      const double angular_jump = rotation_jump(*last_raw_target_transform_, transform);
      if (linear_jump > max_translation_jump_ || angular_jump > max_rotation_jump_) {
        last_raw_target_transform_ = transform;
        last_target_transform_.reset();
        valid_tf_samples_ = 1;
        const std::string reason =
          "target TF discontinuity: translation=" + std::to_string(linear_jump) +
          " m, rotation=" + std::to_string(angular_jump) + " rad, frames '" +
          motion_reference_frame_ + "' <- '" + target_frame + "'";
        last_tf_error_ = reason;
        if (fault_on_failure) {
          latch_fault(reason);
        } else {
          RCLCPP_WARN(get_logger(), "%s", reason.c_str());
        }
        return false;
      }
    }

    last_raw_target_transform_ = transform;
    filter_target_transform(transform);
    valid_tf_samples_ = std::min(valid_tf_samples_ + 1, valid_samples_to_recover_);
    last_tf_error_.clear();
    return true;
  }

  bool handle_invalid_tf(const std::string & reason, bool fault_on_failure)
  {
    last_tf_error_ = reason;
    last_raw_target_transform_.reset();
    last_target_transform_.reset();
    valid_tf_samples_ = 0;
    if (fault_on_failure) {
      latch_fault(reason);
    } else {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "%s", reason.c_str());
    }
    return false;
  }

  void filter_target_transform(const geometry_msgs::msg::TransformStamped & raw)
  {
    const auto current_time = SteadyClock::now();
    if (!last_target_transform_.has_value() || transform_filter_time_constant_ <= 0.0) {
      last_target_transform_ = raw;
      last_filter_update_ = current_time;
      return;
    }

    const double dt = std::max(
      1.0e-6, std::chrono::duration<double>(current_time - last_filter_update_).count());
    const double alpha = std::clamp(
      dt / (transform_filter_time_constant_ + dt), 0.0, 1.0);
    auto filtered = *last_target_transform_;
    filtered.header = raw.header;
    filtered.child_frame_id = raw.child_frame_id;
    double step_x = alpha *
      (raw.transform.translation.x - filtered.transform.translation.x);
    double step_y = alpha *
      (raw.transform.translation.y - filtered.transform.translation.y);
    double step_z = alpha *
      (raw.transform.translation.z - filtered.transform.translation.z);
    const double step_norm = std::sqrt(
      step_x * step_x + step_y * step_y + step_z * step_z);
    const double maximum_translation_step = max_filtered_translation_rate_ * dt;
    if (max_filtered_translation_rate_ > 0.0 && step_norm > maximum_translation_step &&
      step_norm > 1.0e-12)
    {
      const double scale = maximum_translation_step / step_norm;
      step_x *= scale;
      step_y *= scale;
      step_z *= scale;
    }
    filtered.transform.translation.x += step_x;
    filtered.transform.translation.y += step_y;
    filtered.transform.translation.z += step_z;

    tf2::Quaternion previous_q;
    tf2::Quaternion raw_q;
    tf2::fromMsg(filtered.transform.rotation, previous_q);
    tf2::fromMsg(raw.transform.rotation, raw_q);
    if (previous_q.dot(raw_q) < 0.0) {
      raw_q = tf2::Quaternion(-raw_q.x(), -raw_q.y(), -raw_q.z(), -raw_q.w());
    }
    double rotation_fraction = alpha;
    const double angular_distance = previous_q.angleShortestPath(raw_q);
    const double maximum_rotation_step = max_filtered_rotation_rate_ * dt;
    if (max_filtered_rotation_rate_ > 0.0 && angular_distance > maximum_rotation_step &&
      angular_distance > 1.0e-12)
    {
      rotation_fraction = std::min(rotation_fraction, maximum_rotation_step / angular_distance);
    }
    auto filtered_q = previous_q.slerp(raw_q, rotation_fraction);
    filtered_q.normalize();
    filtered.transform.rotation = tf2::toMsg(filtered_q);

    last_target_transform_ = filtered;
    last_filter_update_ = current_time;
  }

  bool joint_state_is_fresh() const
  {
    return joint_state_received_ && seconds_since(last_joint_state_receipt_) <= joint_state_timeout_;
  }

  bool is_hard_servo_status(int8_t status) const
  {
    return status == moveit_msgs::msg::ServoStatus::INVALID ||
           status == moveit_msgs::msg::ServoStatus::HALT_FOR_SINGULARITY ||
           status == moveit_msgs::msg::ServoStatus::HALT_FOR_COLLISION ||
           status == moveit_msgs::msg::ServoStatus::JOINT_BOUND;
  }

  void latch_fault(const std::string & reason)
  {
    if (fault_latched_) {
      return;
    }
    fault_latched_ = true;
    fault_reason_ = reason;
    enabled_ = false;
    schedule_pause();
    RCLCPP_ERROR(get_logger(), "Tracking fault latched: %s", reason.c_str());
  }

  void schedule_pause()
  {
    pause_pending_ = true;
    pause_deadline_ = SteadyClock::now() +
      std::chrono::duration_cast<SteadyClock::duration>(
      std::chrono::duration<double>(servo_pause_delay_));
  }

  void process_pending_pause()
  {
    if (!pause_pending_ || pause_request_in_flight_ || SteadyClock::now() < pause_deadline_) {
      return;
    }
    if (!pause_client_->service_is_ready()) {
      RCLCPP_ERROR_THROTTLE(
        get_logger(), *get_clock(), 2000, "Cannot pause MoveIt Servo: service '%s' unavailable",
        servo_pause_service_.c_str());
      return;
    }
    pause_pending_ = false;
    send_pause_request(true);
  }

  void send_pause_request(bool pause)
  {
    auto request = std::make_shared<std_srvs::srv::SetBool::Request>();
    request->data = pause;
    pause_request_in_flight_ = true;
    pause_client_->async_send_request(
      request,
      [this, pause](rclcpp::Client<std_srvs::srv::SetBool>::SharedFuture future) {
        pause_request_in_flight_ = false;
        try {
          const auto response = future.get();
          if (!response->success) {
            RCLCPP_ERROR(
              get_logger(), "MoveIt Servo pause request failed: %s", response->message.c_str());
            if (pause) {
              schedule_pause();
            } else {
              latch_fault("MoveIt Servo rejected unpause request");
            }
          }
        } catch (const std::exception & error) {
          RCLCPP_ERROR(get_logger(), "MoveIt Servo pause service failed: %s", error.what());
          if (pause) {
            schedule_pause();
          } else {
            latch_fault("MoveIt Servo unpause service call failed");
          }
        }
      });
  }

  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::unique_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pose_publisher_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr preview_publisher_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr captured_target_publisher_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr target_subscription_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_state_subscription_;
  rclcpp::Subscription<moveit_msgs::msg::ServoStatus>::SharedPtr servo_status_subscription_;
  rclcpp::Client<std_srvs::srv::SetBool>::SharedPtr pause_client_;
  rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr enable_service_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr capture_service_;
  rclcpp::TimerBase::SharedPtr timer_;

  std::optional<geometry_msgs::msg::PoseStamped> target_;
  std::optional<geometry_msgs::msg::PoseStamped> last_published_command_;
  std::optional<geometry_msgs::msg::TransformStamped> last_raw_target_transform_;
  std::optional<geometry_msgs::msg::TransformStamped> last_target_transform_;
  std::unordered_map<std::string, double> joint_positions_;
  std::string target_topic_;
  std::string pose_command_topic_;
  std::string preview_topic_;
  std::string joint_state_topic_;
  std::string servo_status_topic_;
  std::string servo_pause_service_;
  std::string planning_frame_;
  std::string motion_reference_frame_;
  std::string tracked_frame_;
  std::string servo_command_frame_;
  std::string capture_target_frame_;
  std::vector<std::string> enable_guard_joints_;
  std::vector<double> enable_guard_lower_bounds_;
  std::vector<double> enable_guard_upper_bounds_;
  std::string recording_ready_file_;
  std::string fault_reason_;
  std::string last_tf_error_;
  std::string last_servo_status_message_;
  double republish_rate_;
  double tf_timeout_;
  double max_translation_jump_;
  double max_rotation_jump_;
  double transform_filter_time_constant_;
  double max_filtered_translation_rate_;
  double max_filtered_rotation_rate_;
  double command_position_deadband_;
  double command_rotation_deadband_;
  double joint_state_timeout_;
  double servo_status_timeout_;
  double servo_status_grace_period_;
  double servo_pause_delay_;
  double max_initial_translation_error_;
  double max_initial_rotation_error_;
  int64_t valid_samples_to_recover_;
  int64_t valid_tf_samples_{0};
  int8_t last_servo_status_code_{moveit_msgs::msg::ServoStatus::NO_WARNING};
  bool enabled_{false};
  bool fault_latched_{false};
  bool joint_state_received_{false};
  bool servo_status_received_{false};
  bool pause_pending_{false};
  bool pause_request_in_flight_{false};
  bool require_recording_marker_{false};
  SteadyClock::time_point enabled_at_{SteadyClock::now()};
  SteadyClock::time_point last_joint_state_receipt_{SteadyClock::now()};
  SteadyClock::time_point last_servo_status_receipt_{SteadyClock::now()};
  SteadyClock::time_point pause_deadline_{SteadyClock::now()};
  SteadyClock::time_point last_filter_update_{SteadyClock::now()};
};

}  // namespace kinova_pose_goal

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<kinova_pose_goal::PoseTrackingNode>());
  } catch (const std::exception & error) {
    RCLCPP_FATAL(rclcpp::get_logger("kinova_pose_tracker"), "%s", error.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
