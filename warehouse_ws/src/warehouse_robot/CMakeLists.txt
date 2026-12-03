cmake_minimum_required(VERSION 3.8)
project(warehouse_robot)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# The gate and follower are header-only and ROS-free. Configure with
#   cmake -S . -B build -DWAREHOUSE_STANDALONE=ON
# to build and run their tests on a machine without ROS 2.
option(WAREHOUSE_STANDALONE "Build only the ROS-free core tests" OFF)

if(WAREHOUSE_STANDALONE)
  enable_testing()
  add_executable(test_core test/test_core.cpp)
  target_include_directories(test_core PRIVATE include)
  target_compile_definitions(test_core PRIVATE WAREHOUSE_STANDALONE)
  add_test(NAME test_core COMMAND test_core)
  return()
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(warehouse_interfaces REQUIRED)

add_executable(robot_adapter_node src/robot_adapter_node.cpp)
target_include_directories(robot_adapter_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(robot_adapter_node
  rclcpp rclcpp_action geometry_msgs nav_msgs warehouse_interfaces)

install(TARGETS robot_adapter_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_core test/test_core.cpp)
  target_include_directories(test_core PRIVATE include)
endif()

ament_package()
