# Builds the arm kinematics and pick and place steps, the node that runs them, and their tests

cmake_minimum_required(VERSION 3.8)
project(inspector_manipulation)

# Same warning flags `ros2 pkg create` generates. Treat new warnings as bugs.
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(control_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(shape_msgs REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(moveit_msgs REQUIRED)
find_package(moveit_core REQUIRED)
find_package(moveit_ros_planning_interface REQUIRED)
find_package(inspector_interfaces REQUIRED)

# Kinematics and steps as a plain library so gtest can link it without ROS running
add_library(pick_place src/arm_kinematics.cpp src/pick_place.cpp)
target_include_directories(pick_place PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)

add_executable(pick_place_node src/pick_place_node.cpp src/moveit_arm.cpp)
target_link_libraries(pick_place_node
  pick_place
  rclcpp::rclcpp
  rclcpp_action::rclcpp_action
  Eigen3::Eigen
  moveit_core::moveit_robot_model
  moveit_core::moveit_robot_state
  moveit_core::moveit_robot_trajectory
  moveit_core::moveit_trajectory_processing
  moveit_ros_planning_interface::moveit_move_group_interface
  ${control_msgs_TARGETS}
  ${geometry_msgs_TARGETS}
  ${sensor_msgs_TARGETS}
  ${shape_msgs_TARGETS}
  ${moveit_msgs_TARGETS}
  ${inspector_interfaces_TARGETS})

# Executables go in lib/<package> so `ros2 run inspector_manipulation pick_place_node` finds them
install(TARGETS pick_place pick_place_node
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  # cpplint also demands a copyright line; run it ourselves without that check.
  list(APPEND AMENT_LINT_AUTO_EXCLUDE ament_cmake_cpplint)
  ament_lint_auto_find_test_dependencies()
  find_package(ament_cmake_cpplint REQUIRED)
  ament_cpplint(FILTERS "-legal/copyright")

  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_arm_kinematics test/test_arm_kinematics.cpp)
  target_link_libraries(test_arm_kinematics pick_place)
  ament_add_gtest(test_pick_place test/test_pick_place.cpp)
  target_link_libraries(test_pick_place pick_place)

  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_camera_view test/test_camera_view.py)

  # Runs the real node and MoveIt on a ROS domain no other process uses
  find_package(ament_cmake_ros REQUIRED)
  ament_add_ros_isolated_pytest_test(test_pick_place_node test/test_pick_place_node.py
    TIMEOUT 300)
endif()

ament_package()
