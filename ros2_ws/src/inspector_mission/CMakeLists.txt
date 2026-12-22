# Builds the inspection and delivery state machines, their ROS 2 nodes and tests

cmake_minimum_required(VERSION 3.8)
project(inspector_mission)

# Same warning flags `ros2 pkg create` generates. Treat new warnings as bugs.
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(inspector_interfaces REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)

# The state machines and YAML loaders as a plain library so gtest can link it without ROS running
add_library(mission_logic src/mission_logic.cpp src/delivery_logic.cpp)
target_include_directories(mission_logic PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(mission_logic yaml-cpp::yaml-cpp)

add_executable(mission_node src/mission_node.cpp)
target_link_libraries(mission_node
  mission_logic
  rclcpp::rclcpp
  rclcpp_action::rclcpp_action
  tf2::tf2
  tf2_ros::tf2_ros
  tf2_geometry_msgs::tf2_geometry_msgs
  ${nav2_msgs_TARGETS}
  ${geometry_msgs_TARGETS}
  ${std_msgs_TARGETS}
  ${inspector_interfaces_TARGETS})

add_executable(delivery_node src/delivery_node.cpp)
target_link_libraries(delivery_node
  mission_logic
  rclcpp::rclcpp
  rclcpp_action::rclcpp_action
  tf2::tf2
  tf2_ros::tf2_ros
  tf2_geometry_msgs::tf2_geometry_msgs
  ${nav2_msgs_TARGETS}
  ${geometry_msgs_TARGETS}
  ${inspector_interfaces_TARGETS})

# Executables go in lib/<package> so `ros2 run inspector_mission mission_node` finds them.
install(TARGETS mission_logic mission_node delivery_node
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  # cpplint also demands a copyright line; run it ourselves without that check.
  list(APPEND AMENT_LINT_AUTO_EXCLUDE ament_cmake_cpplint)
  ament_lint_auto_find_test_dependencies()
  find_package(ament_cmake_cpplint REQUIRED)
  ament_cpplint(FILTERS "-legal/copyright")

  # Unit tests for the state machine. `colcon test` runs them.
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_mission_logic test/test_mission_logic.cpp)
  target_link_libraries(test_mission_logic mission_logic)
  ament_add_gtest(test_delivery_logic test/test_delivery_logic.cpp)
  target_link_libraries(test_delivery_logic mission_logic)

  # Runs the real nodes against fake servers, each on a ROS domain no other process uses
  find_package(ament_cmake_ros REQUIRED)
  ament_add_ros_isolated_pytest_test(test_mission_node test/test_mission_node.py
    TIMEOUT 150
    ENV MISSION_NODE=$<TARGET_FILE:mission_node>)
  ament_add_ros_isolated_pytest_test(test_delivery_node test/test_delivery_node.py
    TIMEOUT 200
    ENV DELIVERY_NODE=$<TARGET_FILE:delivery_node>)
endif()

ament_package()
