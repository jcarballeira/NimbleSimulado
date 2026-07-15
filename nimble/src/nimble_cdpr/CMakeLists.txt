cmake_minimum_required(VERSION 3.8)
project(nimble_cdpr)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nimble_interfaces REQUIRED)
find_package(rosidl_default_generators REQUIRED)

# Include directories
include_directories(include)
# Include Eigen3 directories
include_directories(${EIGEN3_INCLUDE_DIR})


# Add service files
#rosidl_generate_interfaces(${PROJECT_NAME}
#  "srv/SetOperationMode.srv"
#)

# Add the library (cdpr_3dof_kinematics)
add_library(cdpr_3dof_kinematics_lib src/cdpr_3dof_kinematics.cpp)
target_include_directories(cdpr_3dof_kinematics_lib PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(cdpr_3dof_kinematics_lib Eigen3)

# Add the library (epos2_can_utils)
add_library(epos2_can_utils src/epos_can_utils.cpp)
target_include_directories(epos2_can_utils PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)

# Executables

####CDPR Controller Node###
add_executable(cdpr_controller src/cdpr_controller.cpp)
ament_target_dependencies(cdpr_controller nimble_interfaces  geometry_msgs sensor_msgs rclcpp)
# Link the library to your target
target_link_libraries(cdpr_controller cdpr_3dof_kinematics_lib epos2_can_utils)

# # Link the generated service interfaces to your node
# rosidl_target_interfaces(cdpr_controller
#   ${PROJECT_NAME} "rosidl_typesupport_cpp"
# )
#################


install(TARGETS
  cdpr_3dof_kinematics_lib
  epos2_can_utils
  cdpr_controller
  DESTINATION lib/${PROJECT_NAME})

#Install launch files, include directories, and config files
install(DIRECTORY launch include config
  DESTINATION share/${PROJECT_NAME}
)

# Install service files (optional, but good practice)
install(DIRECTORY srv
  DESTINATION share/${PROJECT_NAME}
)

set(CMAKE_BUILD_TYPE "Release")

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
