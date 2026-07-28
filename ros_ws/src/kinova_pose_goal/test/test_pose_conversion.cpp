#include <cmath>

#include <gtest/gtest.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Transform.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

#include "kinova_pose_goal/pose_conversion.hpp"

namespace
{
constexpr double kTolerance = 1.0e-9;

geometry_msgs::msg::Pose pose_from_transform(const tf2::Transform & transform)
{
  geometry_msgs::msg::Pose pose;
  pose.position.x = transform.getOrigin().x();
  pose.position.y = transform.getOrigin().y();
  pose.position.z = transform.getOrigin().z();
  pose.orientation = tf2::toMsg(transform.getRotation());
  return pose;
}

void expect_transform_near(
  const geometry_msgs::msg::Pose & actual,
  const tf2::Transform & expected)
{
  tf2::Transform actual_transform;
  tf2::fromMsg(actual, actual_transform);
  EXPECT_NEAR(actual_transform.getOrigin().x(), expected.getOrigin().x(), kTolerance);
  EXPECT_NEAR(actual_transform.getOrigin().y(), expected.getOrigin().y(), kTolerance);
  EXPECT_NEAR(actual_transform.getOrigin().z(), expected.getOrigin().z(), kTolerance);
  const double quaternion_dot = std::abs(
    actual_transform.getRotation().dot(expected.getRotation()));
  EXPECT_NEAR(quaternion_dot, 1.0, kTolerance);
}

TEST(PoseConversion, IdentityToolTransformLeavesPoseUnchanged)
{
  tf2::Quaternion rotation;
  rotation.setRPY(0.2, -0.1, 0.4);
  const tf2::Transform planning_to_tracked(
    rotation, tf2::Vector3(0.4, -0.2, 0.8));
  const tf2::Transform identity(tf2::Quaternion::getIdentity(), tf2::Vector3(0, 0, 0));

  const auto result = kinova_pose_goal::servo_tip_pose_for_tracked_pose(
    pose_from_transform(planning_to_tracked), tf2::toMsg(identity));
  expect_transform_near(result, planning_to_tracked);
}

TEST(PoseConversion, RemovesFixedEndEffectorOffsetFromServoTarget)
{
  tf2::Quaternion servo_rotation;
  servo_rotation.setRPY(-0.3, 0.25, 1.0);
  const tf2::Transform planning_to_servo(
    servo_rotation, tf2::Vector3(0.35, 0.12, 0.72));

  tf2::Quaternion tool_rotation;
  tool_rotation.setRPY(M_PI, 0.0, 0.0);
  const tf2::Transform servo_to_tracked(
    tool_rotation, tf2::Vector3(0.0, 0.0, -0.061525));
  const tf2::Transform planning_to_tracked = planning_to_servo * servo_to_tracked;

  const auto result = kinova_pose_goal::servo_tip_pose_for_tracked_pose(
    pose_from_transform(planning_to_tracked), tf2::toMsg(servo_to_tracked));
  expect_transform_near(result, planning_to_servo);
}
}  // namespace
