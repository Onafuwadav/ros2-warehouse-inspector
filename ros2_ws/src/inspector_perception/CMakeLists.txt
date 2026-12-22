# Builds the ArUco detector, box detector and blur injector nodes, and their gtests

cmake_minimum_required(VERSION 3.8)
project(inspector_perception)

# Same warning flags `ros2 pkg create` generates. Treat new warnings as bugs.
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(inspector_interfaces REQUIRED)

# OpenCV 4.6 keeps ArUco in the contrib "aruco" module (it moved to objdetect in 4.7)
find_package(OpenCV REQUIRED COMPONENTS core imgproc calib3d aruco)

# Image processing as a plain library so gtest can link it without ROS running
add_library(image_processing src/aruco_detector.cpp src/blur.cpp src/box_finder.cpp)
target_include_directories(image_processing PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(image_processing ${OpenCV_LIBS})

add_executable(aruco_detector_node src/aruco_detector_node.cpp)
target_link_libraries(aruco_detector_node
  image_processing
  rclcpp::rclcpp
  cv_bridge::cv_bridge
  ${sensor_msgs_TARGETS}
  ${inspector_interfaces_TARGETS})

add_executable(box_detector_node src/box_detector_node.cpp)
target_link_libraries(box_detector_node
  image_processing
  rclcpp::rclcpp
  cv_bridge::cv_bridge
  tf2::tf2
  tf2_ros::tf2_ros
  ${geometry_msgs_TARGETS}
  ${sensor_msgs_TARGETS}
  ${inspector_interfaces_TARGETS})

add_executable(blur_injector_node src/blur_injector_node.cpp)
target_link_libraries(blur_injector_node
  image_processing
  rclcpp::rclcpp
  cv_bridge::cv_bridge
  ${rcl_interfaces_TARGETS}
  ${sensor_msgs_TARGETS})

# Executables go in lib/<package> so `ros2 run inspector_perception <name>` finds them
install(TARGETS image_processing aruco_detector_node box_detector_node blur_injector_node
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

  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_aruco_detector test/test_aruco_detector.cpp)
  target_link_libraries(test_aruco_detector image_processing)
  ament_add_gtest(test_box_finder test/test_box_finder.cpp)
  target_link_libraries(test_box_finder image_processing)
  ament_add_gtest(test_blur test/test_blur.cpp)
  target_link_libraries(test_blur image_processing)

  # Runs the real node on a ROS domain no other process uses
  find_package(ament_cmake_ros REQUIRED)
  ament_add_ros_isolated_pytest_test(test_box_detector_node test/test_box_detector_node.py
    TIMEOUT 150
    ENV BOX_DETECTOR_NODE=$<TARGET_FILE:box_detector_node>)
endif()

ament_package()
