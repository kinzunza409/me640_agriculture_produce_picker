#include <cmath>
#include <utility>

#include <gtest/gtest.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>

#include "kinova_pose_goal/imu_compensation.hpp"

namespace
{
constexpr double kTolerance = 1.0e-6;

TEST(ImuCompensation, LevelBaseNeedsNoRotation)
{
  const auto correction = kinova_pose_goal::base_to_level_target_orientation(
    0.0, 0.0, 0.0, 0.0, 0.0);
  EXPECT_NEAR(correction.x(), 0.0, kTolerance);
  EXPECT_NEAR(correction.y(), 0.0, kTolerance);
  EXPECT_NEAR(correction.z(), 0.0, kTolerance);
  EXPECT_NEAR(std::abs(correction.w()), 1.0, kTolerance);
}

TEST(ImuCompensation, RearFacingSensorExtrinsicRecoversBaseOrientation)
{
  tf2::Quaternion world_from_base;
  world_from_base.setRPY(5.0 * M_PI / 180.0, -3.0 * M_PI / 180.0, 0.4);
  tf2::Quaternion base_from_sensor;
  base_from_sensor.setRPY(0.0, 0.0, M_PI);
  tf2::Quaternion world_from_sensor = world_from_base * base_from_sensor;
  world_from_sensor.normalize();

  const auto recovered = kinova_pose_goal::world_from_base_orientation(
    world_from_sensor, base_from_sensor);
  const double dot = std::abs(
    recovered.x() * world_from_base.x() + recovered.y() * world_from_base.y() +
    recovered.z() * world_from_base.z() + recovered.w() * world_from_base.w());
  EXPECT_NEAR(dot, 1.0, kTolerance);
}

TEST(ImuCompensation, PositiveRollProducesOppositeCorrection)
{
  const double five_degrees = 5.0 * M_PI / 180.0;
  const auto correction = kinova_pose_goal::base_to_level_target_orientation(
    0.0, 0.0, 0.0, five_degrees, 0.0);
  double roll = 0.0;
  double pitch = 0.0;
  double yaw = 0.0;
  tf2::Matrix3x3(correction).getRPY(roll, pitch, yaw);
  EXPECT_NEAR(roll, -five_degrees, kTolerance);
  EXPECT_NEAR(pitch, 0.0, kTolerance);
}

TEST(ImuCompensation, PositiveAndNegativePitchProduceOppositeCorrection)
{
  const double four_degrees = 4.0 * M_PI / 180.0;
  for (const double input_pitch : {four_degrees, -four_degrees}) {
    const auto correction = kinova_pose_goal::base_to_level_target_orientation(
      0.0, 0.0, 0.0, 0.0, input_pitch);
    double roll = 0.0;
    double pitch = 0.0;
    double yaw = 0.0;
    tf2::Matrix3x3(correction).getRPY(roll, pitch, yaw);
    EXPECT_NEAR(roll, 0.0, kTolerance);
    EXPECT_NEAR(pitch, -input_pitch, kTolerance);
  }
}

TEST(ImuCompensation, CompositeOrientationCancelsRollAndPitchAtAnyYaw)
{
  const double baseline_roll = 1.0 * M_PI / 180.0;
  const double baseline_pitch = -1.5 * M_PI / 180.0;
  for (const double yaw : {0.0, 0.7, M_PI}) {
    for (const auto & disturbance : {
        std::pair<double, double>{5.0 * M_PI / 180.0, 0.0},
        std::pair<double, double>{-5.0 * M_PI / 180.0, 0.0},
        std::pair<double, double>{0.0, 4.0 * M_PI / 180.0},
        std::pair<double, double>{0.0, -4.0 * M_PI / 180.0}})
    {
      const auto compensated = kinova_pose_goal::world_from_compensated_target(
        baseline_roll, baseline_pitch, yaw, disturbance.first, disturbance.second);
      double roll = 0.0;
      double pitch = 0.0;
      double compensated_yaw = 0.0;
      tf2::Matrix3x3(compensated).getRPY(roll, pitch, compensated_yaw);
      EXPECT_NEAR(roll, baseline_roll, kTolerance);
      EXPECT_NEAR(pitch, baseline_pitch, kTolerance);
      EXPECT_NEAR(kinova_pose_goal::angle_delta(compensated_yaw, yaw), 0.0, kTolerance);
    }
  }
}

TEST(ImuCompensation, VehicleYawIsNotCompensated)
{
  const auto correction = kinova_pose_goal::base_to_level_target_orientation(
    0.0, 0.0, 1.2, 0.0, 0.0);
  double roll = 0.0;
  double pitch = 0.0;
  double yaw = 0.0;
  tf2::Matrix3x3(correction).getRPY(roll, pitch, yaw);
  EXPECT_NEAR(roll, 0.0, kTolerance);
  EXPECT_NEAR(pitch, 0.0, kTolerance);
  EXPECT_NEAR(yaw, 0.0, kTolerance);
}

TEST(ImuCompensation, HeaveIsBounded)
{
  kinova_pose_goal::HeaveParameters parameters;
  parameters.acceleration_deadband = 0.0;
  parameters.max_position = 0.02;
  parameters.max_velocity = 1.0;
  parameters.max_output_rate = 1.0;
  kinova_pose_goal::HeaveEstimator estimator(parameters);
  for (int index = 0; index < 200; ++index) {
    estimator.update(5.0, 0.01, true);
  }
  EXPECT_LE(std::abs(estimator.position()), 0.02 + kTolerance);
}

TEST(ImuCompensation, DisabledHeaveIsZeroAndResets)
{
  kinova_pose_goal::HeaveParameters parameters;
  parameters.acceleration_deadband = 0.0;
  kinova_pose_goal::HeaveEstimator estimator(parameters);
  estimator.update(1.0, 0.1, true);
  EXPECT_NE(estimator.velocity(), 0.0);
  EXPECT_DOUBLE_EQ(estimator.update(1.0, 0.1, false), 0.0);
  EXPECT_DOUBLE_EQ(estimator.velocity(), 0.0);
}

TEST(ImuCompensation, StationaryEstimateDecays)
{
  kinova_pose_goal::HeaveParameters parameters;
  parameters.acceleration_deadband = 0.0;
  parameters.velocity_decay_time_constant = 0.2;
  parameters.position_decay_time_constant = 0.5;
  kinova_pose_goal::HeaveEstimator estimator(parameters);
  for (int index = 0; index < 20; ++index) {
    estimator.update(1.0, 0.01, true);
  }
  const double initial = std::abs(estimator.position());
  for (int index = 0; index < 300; ++index) {
    estimator.update(0.0, 0.01, true);
  }
  EXPECT_LT(std::abs(estimator.position()), initial * 0.05);
}
}  // namespace
