cmake_minimum_required(VERSION 3.8)
project(h3_over_can)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(nimble_interfaces REQUIRED)
find_package(sensor_msgs REQUIRED)
#find_package(rosidl_default_generators REQUIRED)

# Include directories
include_directories(include)
# Include Eigen3 directories
include_directories(${EIGEN3_INCLUDE_DIR})

# Add the library (h3_can_utils)
add_library(h3_can_utils src/h3_can_utils.cpp)
target_include_directories(h3_can_utils PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)

####H3 can to ROS###
add_executable(h3_can_to_ros_node src/h3_can_to_ros_node.cpp)
ament_target_dependencies(h3_can_to_ros_node rclcpp std_msgs sensor_msgs)
target_link_libraries(h3_can_to_ros_node h3_can_utils)


install(TARGETS
  h3_can_utils
  h3_can_to_ros_node
  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY launch include config
  DESTINATION share/${PROJECT_NAME})

# # Install service files (optional, but good practice)
# install(DIRECTORY srv
#   DESTINATION share/${PROJECT_NAME}
# )

#set(CMAKE_BUILD_TYPE "Release")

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

ament_package()
