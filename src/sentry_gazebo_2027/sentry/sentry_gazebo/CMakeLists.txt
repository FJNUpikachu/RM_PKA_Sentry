cmake_minimum_required(VERSION 3.8)
project(sentry_gazebo)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)

add_executable(livox_mid360_sim_node src/livox_mid360_sim_node.cpp)
ament_target_dependencies(livox_mid360_sim_node rclcpp sensor_msgs)

install(TARGETS livox_mid360_sim_node
  DESTINATION lib/${PROJECT_NAME})

set(REPOSITORY_RESOURCE_DIR
  "${CMAKE_CURRENT_SOURCE_DIR}/../../resource")

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME})
install(FILES worlds/sentry_empty.world
  DESTINATION share/${PROJECT_NAME}/worlds)
install(DIRECTORY "${REPOSITORY_RESOURCE_DIR}/"
  DESTINATION share/${PROJECT_NAME}/resource)

ament_package()
