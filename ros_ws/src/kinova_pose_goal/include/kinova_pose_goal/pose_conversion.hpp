#ifndef KINOVA_POSE_GOAL__POSE_CONVERSION_HPP_
#define KINOVA_POSE_GOAL__POSE_CONVERSION_HPP_

#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/transform.hpp>
#include <tf2/LinearMath/Transform.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

namespace kinova_pose_goal
{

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
