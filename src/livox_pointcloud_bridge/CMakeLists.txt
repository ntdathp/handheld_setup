cmake_minimum_required(VERSION 3.8)
project(livox_pointcloud_bridge)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(livox_ros_driver2 REQUIRED)

add_executable(custom_to_pointcloud2 src/custom_to_pointcloud2.cpp)
target_compile_features(custom_to_pointcloud2 PUBLIC cxx_std_17)
target_compile_options(custom_to_pointcloud2 PRIVATE -Wall -Wextra -Wpedantic)
target_include_directories(custom_to_pointcloud2 PRIVATE include)
ament_target_dependencies(custom_to_pointcloud2 rclcpp sensor_msgs livox_ros_driver2)

install(TARGETS custom_to_pointcloud2 DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_conversion test/test_conversion.cpp)
  target_compile_features(test_conversion PUBLIC cxx_std_17)
  target_include_directories(test_conversion PRIVATE include)
  ament_target_dependencies(test_conversion sensor_msgs livox_ros_driver2)
endif()

ament_package()
