cmake_minimum_required(VERSION 3.8)
project(hb_description)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
# uncomment the following section in order to fill in
# further dependencies manually.
# find_package(<dependency> REQUIRED)
find_package(gz_ros2_control REQUIRED)

# Gazebo system plugins: gz_ros2_control and the link attacher used in Task 2.
# An environment hook adds both to the plugin path when the workspace is sourced.
get_filename_component(GZ_ROS2_CONTROL_LIB_DIR "${gz_ros2_control_DIR}/../../../lib" ABSOLUTE)
install(FILES ${CMAKE_CURRENT_SOURCE_DIR}/../libignition_link_attacher.so
  DESTINATION lib/${PROJECT_NAME}
)
ament_environment_hooks("${CMAKE_CURRENT_SOURCE_DIR}/env-hooks/${PROJECT_NAME}.dsv.in")

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

install(
  DIRECTORY
    config
    launch
    worlds
    models
  DESTINATION
    share/${PROJECT_NAME}/
)

install(PROGRAMS launch/box_placer_1b
  DESTINATION lib/${PROJECT_NAME}
)

install(PROGRAMS launch/box_placer_2a
  DESTINATION lib/${PROJECT_NAME}
)

install(PROGRAMS launch/box_placer_2b
  DESTINATION lib/${PROJECT_NAME}
)

install(PROGRAMS launch/autoeval_1b
  DESTINATION lib/${PROJECT_NAME}
)
install(PROGRAMS launch/hb_bridge
  DESTINATION lib/${PROJECT_NAME}
)
install(PROGRAMS
  DESTINATION lib/${PROJECT_NAME}
)


ament_package()