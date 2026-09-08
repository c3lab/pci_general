cmake_minimum_required(VERSION 3.8)
project(pci_general)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(trajectory_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(mav_msgs REQUIRED)
find_package(planner_control_interface REQUIRED)
find_package(planner_msgs REQUIRED)
find_package(Eigen3 REQUIRED)

set(PCI_GENERAL_DEPS
  rclcpp
  geometry_msgs
  nav_msgs
  sensor_msgs
  std_msgs
  std_srvs
  trajectory_msgs
  visualization_msgs
  tf2
  tf2_geometry_msgs
  mav_msgs
  planner_control_interface
  planner_msgs
)

# mav_comm's ROS 2 branch installs its plain C++ headers as
# <prefix>/include/mav_msgs/*.hpp but exports only <prefix>/include/mav_msgs,
# so <mav_msgs/conversions.hpp> -- and the "mav_msgs/common.hpp" that header
# includes itself -- need the parent directory on the search path as well.
set(MAV_MSGS_PARENT_INCLUDE_DIRS "")
foreach(_dir ${mav_msgs_INCLUDE_DIRS})
  get_filename_component(_parent "${_dir}" DIRECTORY)
  list(APPEND MAV_MSGS_PARENT_INCLUDE_DIRS "${_parent}")
endforeach()

add_library(${PROJECT_NAME} SHARED
  src/pci_general.cpp)

target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_include_directories(${PROJECT_NAME} SYSTEM PUBLIC
  ${MAV_MSGS_PARENT_INCLUDE_DIRS}
  ${EIGEN3_INCLUDE_DIRS})

ament_target_dependencies(${PROJECT_NAME} ${PCI_GENERAL_DEPS})

# Same warning set the ROS 1 build used.
target_compile_options(${PROJECT_NAME} PRIVATE -Werror=return-type)

add_executable(pci_general_ros_node src/pci_general_ros_node.cpp)
target_link_libraries(pci_general_ros_node ${PROJECT_NAME})
ament_target_dependencies(pci_general_ros_node ${PCI_GENERAL_DEPS})

install(DIRECTORY include/ DESTINATION include)
install(TARGETS ${PROJECT_NAME}
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)
install(TARGETS pci_general_ros_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_include_directories(include)
ament_export_dependencies(${PCI_GENERAL_DEPS} Eigen3)

ament_package()
