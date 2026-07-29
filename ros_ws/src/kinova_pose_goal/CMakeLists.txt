cmake_minimum_required(VERSION 3.16)
project(kinova_pose_goal)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(moveit_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)

add_executable(pose_tracking_node src/pose_tracking_node.cpp)
target_include_directories(pose_tracking_node PRIVATE include)
target_compile_features(pose_tracking_node PUBLIC cxx_std_17)
ament_target_dependencies(
  pose_tracking_node
  geometry_msgs
  moveit_msgs
  rclcpp
  sensor_msgs
  std_srvs
  tf2
  tf2_geometry_msgs
  tf2_ros
)

add_executable(imu_target_frame_node src/imu_target_frame_node.cpp)
target_include_directories(imu_target_frame_node PRIVATE include)
target_compile_features(imu_target_frame_node PUBLIC cxx_std_17)
ament_target_dependencies(
  imu_target_frame_node
  geometry_msgs
  rclcpp
  sensor_msgs
  std_srvs
  tf2
  tf2_geometry_msgs
  tf2_ros
)

install(DIRECTORY include/ DESTINATION include)
install(
  TARGETS
    pose_tracking_node
    imu_target_frame_node
  DESTINATION lib/${PROJECT_NAME}
)
install(
  PROGRAMS scripts/hardware_stability_report.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME hardware_stability_report
)
install(
  PROGRAMS scripts/record_hardware_stability_bag.sh
  DESTINATION lib/${PROJECT_NAME}
  RENAME record_hardware_stability_bag
)
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_gtest(test_imu_compensation test/test_imu_compensation.cpp)
  if(TARGET test_imu_compensation)
    target_include_directories(test_imu_compensation PRIVATE include)
    target_compile_features(test_imu_compensation PUBLIC cxx_std_17)
    ament_target_dependencies(test_imu_compensation tf2)
  endif()

  ament_add_gtest(test_pose_conversion test/test_pose_conversion.cpp)
  if(TARGET test_pose_conversion)
    target_include_directories(test_pose_conversion PRIVATE include)
    target_compile_features(test_pose_conversion PUBLIC cxx_std_17)
    ament_target_dependencies(
      test_pose_conversion
      geometry_msgs
      tf2
      tf2_geometry_msgs
    )
  endif()

  ament_add_pytest_test(
    test_hardware_stability_report
    test/test_hardware_stability_report.py
  )
endif()

ament_package()
