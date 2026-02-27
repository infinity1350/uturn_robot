cmake_minimum_required(VERSION 3.0.2)
project(uturn_robot)

## Use C++14
add_compile_options(-std=c++14)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  std_msgs
  geometry_msgs
  sensor_msgs
  nav_msgs
  tf
  message_generation
  gazebo_ros
)

## Generate service files
add_service_files(
  FILES
  UTurn.srv
)

generate_messages(
  DEPENDENCIES
  std_msgs
)

catkin_package(
  INCLUDE_DIRS include
  LIBRARIES uturn_robot
  CATKIN_DEPENDS
    roscpp
    std_msgs
    geometry_msgs
    sensor_msgs
    nav_msgs
    tf
    message_runtime
)

include_directories(
  include
  ${catkin_INCLUDE_DIRS}
)

## Build the UTurn node
add_executable(uturn_node src/uturn_node.cpp)
add_dependencies(uturn_node ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})
target_link_libraries(uturn_node ${catkin_LIBRARIES})

## Install
install(TARGETS uturn_node
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY launch urdf worlds rviz
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)