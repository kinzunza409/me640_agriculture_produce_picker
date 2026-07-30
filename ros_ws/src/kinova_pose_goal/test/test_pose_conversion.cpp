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

TEST(PoseConversion, CapturedTargetRoundTripsThroughMotionFrame)
{
  tf2::Quaternion motion_to_target_rotation;
  motion_to_target_rotation.setRPY(-0.12, 0.08, 0.35);
  const tf2::Transform motion_to_target(
    motion_to_target_rotation, tf2::Vector3(0.7, -0.2, 0.15));

  tf2::Quaternion planning_to_tracked_rotation;
  planning_to_tracked_rotation.setRPY(0.3, -0.25, 1.1);
  const tf2::Transform planning_to_tracked(
    planning_to_tracked_rotation, tf2::Vector3(0.42, 0.05, 0.61));

  const auto captured = kinova_pose_goal::capture_pose_in_target_frame(
    tf2::toMsg(motion_to_target), pose_from_transform(planning_to_tracked));
  const auto reconstructed = kinova_pose_goal::transform_pose(
    tf2::toMsg(motion_to_target), captured);
  expect_transform_near(reconstructed, planning_to_tracked);
}

TEST(PoseConversion, RearFacingMountCompensatesPositiveHuskyRoll)
{
  tf2::Quaternion mount_rotation;
  mount_rotation.setRPY(0.0, 0.0, M_PI);
  const tf2::Transform husky_to_arm(
    mount_rotation, tf2::Vector3(0.0, 0.0, 0.245));

  const tf2::Transform world_to_husky_at_capture(
    tf2::Quaternion::getIdentity(), tf2::Vector3(0.0, 0.0, 0.0));
  const tf2::Transform world_to_arm_at_capture =
    world_to_husky_at_capture * husky_to_arm;
  const tf2::Transform world_to_target(
    tf2::Quaternion::getIdentity(), tf2::Vector3(0.8, 0.0, 0.6));

  tf2::Quaternion arm_to_ee_rotation;
  arm_to_ee_rotation.setRPY(0.1, -0.2, 0.4);
  const tf2::Transform arm_to_ee_at_capture(
    arm_to_ee_rotation, tf2::Vector3(0.45, 0.0, 0.55));
  const tf2::Transform world_to_ee_at_capture =
    world_to_arm_at_capture * arm_to_ee_at_capture;

  const tf2::Transform arm_to_target_at_capture =
    world_to_arm_at_capture.inverse() * world_to_target;
  const auto captured_target_pose = kinova_pose_goal::capture_pose_in_target_frame(
    tf2::toMsg(arm_to_target_at_capture), pose_from_transform(arm_to_ee_at_capture));

  tf2::Quaternion positive_husky_roll;
  positive_husky_roll.setRPY(10.0 * M_PI / 180.0, 0.0, 0.0);
  const tf2::Transform world_to_husky_tilted(
    positive_husky_roll, tf2::Vector3(0.0, 0.0, 0.0));
  const tf2::Transform world_to_arm_tilted =
    world_to_husky_tilted * husky_to_arm;
  const tf2::Transform arm_to_target_tilted =
    world_to_arm_tilted.inverse() * world_to_target;

  const auto arm_command = kinova_pose_goal::transform_pose(
    tf2::toMsg(arm_to_target_tilted), captured_target_pose);
  tf2::Transform arm_to_ee_command;
  tf2::fromMsg(arm_command, arm_to_ee_command);
  const tf2::Transform resulting_world_to_ee =
    world_to_arm_tilted * arm_to_ee_command;

  expect_transform_near(pose_from_transform(resulting_world_to_ee), world_to_ee_at_capture);
}
}  // namespace
