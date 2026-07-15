cmake_minimum_required(VERSION 3.8)
project(nimble)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 11)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nimble_interfaces REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(trajectory_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(QT NAMES Qt6 Qt5 COMPONENTS Widgets REQUIRED)
find_package(Qt5 REQUIRED COMPONENTS Widgets)
find_package(Qt5 REQUIRED COMPONENTS Core Gui Widgets SerialPort)

qt_add_resources(PROJECT_SOURCES src/resources.qrc)

# Procesar archivos .ui
set(UIS_HEADERS
    src/mainwindow.ui
    src/ventanaemergente1.ui
    src/ventanaemergente2.ui
    src/ventanaemergente3.ui
)
qt5_wrap_ui(UIS_HEADERS ${UIS_HEADERS})

# Procesar archivos MOC
set(MOC_HEADERS
    src/articulaciones.h
    src/sensores.h
    src/mainwindow.h
    src/ventanaemergente1.h
    src/ventanaemergente2.h
    src/ventanaemergente3.h
)
qt5_wrap_cpp(MOC_SRC ${MOC_HEADERS})

# Agrega las dependencias de Qt a los ejecutables
set(Qt_LIBRARIES Qt${QT_VERSION_MAJOR}::Widgets)

# Directories
include_directories(include)

# Agregar esta línea para incluir la ruta de los archivos generados
include_directories(${CMAKE_CURRENT_BINARY_DIR})


# Executables
add_executable(kinematic_model src/kinematic_model.cpp)
ament_target_dependencies(kinematic_model rclcpp nimble_interfaces sensor_msgs trajectory_msgs)

add_executable(states_machine src/states_machine.cpp)
ament_target_dependencies(states_machine rclcpp nimble_interfaces sensor_msgs trajectory_msgs std_msgs)

add_executable(control_ZMP src/control_ZMP.cpp src/previewControl/previewClass.cpp src/ZMP/zmpupdate.cpp
    src/zmpNode/zmpnode.cpp)
ament_target_dependencies(control_ZMP rclcpp nimble_interfaces sensor_msgs trajectory_msgs)

add_executable(control_MSD
    src/control_MSD.cpp
    src/mainwindow.cpp
    src/ventanaemergente1.cpp
    src/ventanaemergente2.cpp
    src/ventanaemergente3.cpp
    src/articulaciones.cpp
    src/sensores.cpp
    ${MOC_SRC}
    ${UIS_HEADERS}  # Incluir los archivos generados por .ui
    ${MOC_HEADERS}  # Incluir los archivos generados por .h
    ${PROJECT_SOURCES}
    )

ament_target_dependencies(control_MSD rclcpp nimble_interfaces sensor_msgs trajectory_msgs std_msgs)

add_executable(fake_H3_node src/fake_H3_node.cpp)
ament_target_dependencies(fake_H3_node rclcpp sensor_msgs std_msgs)

add_executable(fake_cables_node src/fake_cables_node.cpp)
ament_target_dependencies(fake_cables_node rclcpp nimble_interfaces sensor_msgs trajectory_msgs std_msgs)

add_executable(gait_control src/gait_control.cpp)
ament_target_dependencies(gait_control rclcpp nimble_interfaces sensor_msgs trajectory_msgs std_msgs)

add_executable(frame src/frame.cpp)
ament_target_dependencies(frame rclcpp sensor_msgs nimble_interfaces)

add_executable(gamming src/gamming.cpp)
ament_target_dependencies(gamming rclcpp nimble_interfaces)

#add_executable(traj_generator_server src/traj_generator_service.cpp)
#ament_target_dependencies(traj_generator_server rclcpp nimble_interfaces)

add_executable(cartesian_traj_server src/cartesian_traj_service.cpp)
ament_target_dependencies(cartesian_traj_server rclcpp nimble_interfaces sensor_msgs trajectory_msgs)

install(TARGETS
  kinematic_model
  control_ZMP
  control_MSD
  fake_H3_node
  fake_cables_node
  gait_control
  gamming
  frame
  states_machine
  #traj_generator_server
  cartesian_traj_server
  DESTINATION lib/${PROJECT_NAME})

install(FILES src/mainwindow.ui
  DESTINATION share/${PROJECT_NAME}/ui)

install(DIRECTORY launch include config
  DESTINATION share/${PROJECT_NAME})

# Python executables
install(PROGRAMS src/hmi.py
  DESTINATION lib/${PROJECT_NAME})
  
#  install(PROGRAMS src/NN.py
#  DESTINATION lib/${PROJECT_NAME})
  
  install(PROGRAMS src/NN_service.py
  DESTINATION lib/${PROJECT_NAME})

target_link_libraries(control_MSD
  Qt5::Core
  Qt5::Gui
  Qt5::Widgets
  Qt5::SerialPort
)

#target_link_libraries(control_MSD
#  ${Qt_LIBRARIES}
#)

# Enlazar otras dependencias
ament_target_dependencies(control_MSD
    rclcpp
    nimble_interfaces
    sensor_msgs
    trajectory_msgs
    std_msgs
)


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
