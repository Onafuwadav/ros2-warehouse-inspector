cmake_minimum_required(VERSION 3.8)
project(inspector_bringup)

find_package(ament_cmake REQUIRED)

# installs files `ros2 launch`
foreach(_dir launch worlds models config maps rviz urdf)
  if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/${_dir}")
    install(DIRECTORY ${_dir} DESTINATION share/${PROJECT_NAME})
  endif()
endforeach()

# Gazebo needs the arm as a plain URDF file, so xacro runs here with paths into the source folder
find_program(XACRO xacro REQUIRED)
set(_arm_urdf "${CMAKE_CURRENT_BINARY_DIR}/inspector_arm.urdf")
set(_arm_sources
  "${CMAKE_CURRENT_SOURCE_DIR}/urdf/arm_for_gazebo.urdf.xacro"
  "${CMAKE_CURRENT_SOURCE_DIR}/urdf/arm.urdf.xacro"
  "${CMAKE_CURRENT_SOURCE_DIR}/config/arm.yaml")
add_custom_command(
  OUTPUT "${_arm_urdf}"
  COMMAND "${XACRO}" "${CMAKE_CURRENT_SOURCE_DIR}/urdf/arm_for_gazebo.urdf.xacro"
    "config:=${CMAKE_CURRENT_SOURCE_DIR}/config/arm.yaml" -o "${_arm_urdf}"
  DEPENDS ${_arm_sources}
  VERBATIM)
add_custom_target(arm_urdf ALL DEPENDS "${_arm_urdf}")
install(FILES "${_arm_urdf}" DESTINATION share/${PROJECT_NAME}/urdf)

# source install/setup.bash adds models folder to path so Gazebo can find warehouse models
if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/hooks/${PROJECT_NAME}.dsv.in")
  ament_environment_hooks("${CMAKE_CURRENT_SOURCE_DIR}/hooks/${PROJECT_NAME}.dsv.in")
endif()

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_pytest REQUIRED)
  # xacro finds the config files in the installed package
  ament_add_pytest_test(test_config test/test_config.py
    APPEND_ENV "AMENT_PREFIX_PATH=${CMAKE_INSTALL_PREFIX}")
endif()

ament_package()
