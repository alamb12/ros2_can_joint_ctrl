cmake_minimum_required(VERSION 3.16)
project(ros2_can_joint_ctrl LANGUAGES CXX)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic -O2)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(sensor_msgs REQUIRED)

include_directories(include)

# 1. SocketCAN <-> ROS2 Bridge Node (with Heartbeat Watchdog & QoS split)
add_executable(can_bridge_node src/can_bridge_node.cpp)
ament_target_dependencies(can_bridge_node rclcpp std_msgs std_srvs sensor_msgs)

# 2. Simulated Servo Joint Actuator (communicates purely over SocketCAN vcan0/can0)
add_executable(joint_sim_node src/joint_sim_node.cpp)
ament_target_dependencies(joint_sim_node rclcpp std_srvs)

# 3. Trajectory Controller & Real-Time Benchmark Node
add_executable(trajectory_bench_node src/trajectory_bench_node.cpp)
ament_target_dependencies(trajectory_bench_node rclcpp std_msgs std_srvs sensor_msgs)

install(TARGETS
  can_bridge_node
  joint_sim_node
  trajectory_bench_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY
  include/
  launch/
  config/
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  add_executable(test_core tests/test_core.cpp)
  target_include_directories(test_core PRIVATE include)
  add_test(NAME test_core COMMAND test_core)
endif()

ament_package()
