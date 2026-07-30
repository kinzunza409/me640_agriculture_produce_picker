#ifndef KINOVA_POSE_GOAL__POSE_CONVERSION_HPP_
#define KINOVA_POSE_GOAL__POSE_CONVERSION_HPP_

#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/transform.hpp>
#include <tf2/LinearMath/Transform.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

namespace kinova_pose_goal
{

inline geometry_msgs::msg::Pose transform_pose(
  const geometry_msgs::msg::Transform & parent_to_child_transform,
  const geometry_msgs::msg::Pose & child_pose)
{
  tf2::Transform parent_to_child;
  tf2::Transform child_to_pose;
  tf2::fromMsg(parent_to_child_transform, parent_to_child);
  tf2::fromMsg(child_pose, child_to_pose);

  const tf2::Transform parent_to_pose = parent_to_child * child_to_pose;
  geometry_msgs::msg::Pose result;
  result.position.x = parent_to_pose.getOrigin().x();
  result.position.y = parent_to_pose.getOrigin().y();
  result.position.z = parent_to_pose.getOrigin().z();
  result.orientation = tf2::toMsg(parent_to_pose.getRotation());
  return result;
}

inline geometry_msgs::msg::Pose capture_pose_in_target_frame(
  const geometry_msgs::msg::Transform & motion_to_target_transform,
  const geometry_msgs::msg::Pose & planning_to_tracked_pose)
{
  tf2::Transform motion_to_target;
  tf2::Transform planning_to_tracked;
  tf2::fromMsg(motion_to_target_transform, motion_to_target);
  tf2::fromMsg(planning_to_tracked_pose, planning_to_tracked);

  // The motion-reference frame is the physical Kinova mount. Its numerical
  // coordinates are therefore intentionally aligned with MoveIt's planning
  // frame even though the two live in separate TF trees.
  const tf2::Transform target_to_tracked =
    motion_to_target.inverse() * planning_to_tracked;

  geometry_msgs::msg::Pose result;
  result.position.x = target_to_tracked.getOrigin().x();
  result.position.y = target_to_tracked.getOrigin().y();
  result.position.z = target_to_tracked.getOrigin().z();
  result.orientation = tf2::toMsg(target_to_tracked.getRotation());
  return result;
}

inline geometry_msgs::msg::Pose servo_tip_pose_for_tracked_pose(
  const geometry_msgs::msg::Pose & planning_to_tracked_pose,
  const geometry_msgs::msg::Transform & servo_to_tracked_transform)
{
  tf2::Transform planning_to_tracked;
  tf2::Transform servo_to_tracked;
  tf2::fromMsg(planning_to_tracked_pose, planning_to_tracked);
  tf2::fromMsg(servo_to_tracked_transform, servo_to_tracked);

  const tf2::Transform planning_to_servo =
    planning_to_tracked * servo_to_tracked.inverse();

  geometry_msgs::msg::Pose result;
  result.position.x = planning_to_servo.getOrigin().x();
  result.position.y = planning_to_servo.getOrigin().y();
  result.position.z = planning_to_servo.getOrigin().z();
  result.orientation = tf2::toMsg(planning_to_servo.getRotation());
  return result;
}

}  // namespace kinova_pose_goal

#endif  // KINOVA_POSE_GOAL__POSE_CONVERSION_HPP_
