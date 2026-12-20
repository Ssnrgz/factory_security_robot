cmake_minimum_required(VERSION 3.8)
project(factory_security_robot)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# The detector fits every scan to the map (15 Hz); unoptimised that takes ~30 ms.
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(OpenCV REQUIRED)

# 0. ROS-independent geometry (clustering, association, arc rollout), unit-tested
add_library(fsr_geometry STATIC src/geometry.cpp)
target_include_directories(fsr_geometry PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)

# 0b. ROS-independent anomaly logic (map comparison, registry, snapshots), unit-tested
add_library(fsr_anomaly STATIC src/anomaly.cpp)
target_include_directories(fsr_anomaly PUBLIC ${OpenCV_INCLUDE_DIRS})
target_link_libraries(fsr_anomaly fsr_geometry ${OpenCV_LIBS})

# 1. C++17 LiDAR + Camera Dynamic Obstacle Detector
add_executable(dynamic_obstacle_detector src/dynamic_obstacle_detector.cpp)
target_link_libraries(dynamic_obstacle_detector fsr_anomaly)
ament_target_dependencies(dynamic_obstacle_detector
  rclcpp
  std_msgs
  sensor_msgs
  geometry_msgs
  visualization_msgs
  nav_msgs
  cv_bridge
  tf2
  tf2_ros
  tf2_geometry_msgs
)

# 2. C++17 44-Waypoint Nav2 Patrol Manager
add_executable(patrol_manager_node src/patrol_manager_node.cpp)
ament_target_dependencies(patrol_manager_node
  rclcpp
  rclcpp_action
  std_msgs
  geometry_msgs
  visualization_msgs
  nav2_msgs
  tf2
  tf2_geometry_msgs
)

# 3. C++17 Autonomous Frontier + Follow-the-Gap Explorer for SLAM Mapping
add_executable(auto_mapper_node src/auto_mapper_node.cpp)
target_link_libraries(auto_mapper_node fsr_geometry)
ament_target_dependencies(auto_mapper_node
  rclcpp
  sensor_msgs
  geometry_msgs
  nav_msgs
  tf2
  tf2_ros
  tf2_geometry_msgs
)

install(TARGETS
  dynamic_obstacle_detector
  patrol_manager_node
  auto_mapper_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY
  behavior_trees
  config
  launch
  maps
  rviz
  test_objects
  urdf
  worlds
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_geometry test/test_geometry.cpp)
  target_link_libraries(test_geometry fsr_geometry)
  ament_add_gtest(test_anomaly test/test_anomaly.cpp)
  target_link_libraries(test_anomaly fsr_anomaly)

  # Every mesh/model the worlds reference must resolve.
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_world_assets test/test_world_assets.py)
  # The committed reference map must fit the patrol world and the route.
  ament_add_pytest_test(test_patrol_map test/test_patrol_map.py)
  # The patrol launch flags a tf2 with the waitForTransform deadlock.
  ament_add_pytest_test(test_launch_tf2_check test/test_launch_tf2_check.py)
endif()

ament_package()
