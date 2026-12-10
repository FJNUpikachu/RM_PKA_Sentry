cmake_minimum_required(VERSION 3.8)
project(sentry_gazebo)

find_package(ament_cmake REQUIRED)

set(REPOSITORY_RESOURCE_DIR
  "${CMAKE_CURRENT_SOURCE_DIR}/../../resource")

install(FILES worlds/sentry_empty.world
  DESTINATION share/${PROJECT_NAME}/worlds)
install(DIRECTORY "${REPOSITORY_RESOURCE_DIR}/"
  DESTINATION share/${PROJECT_NAME}/resource)

ament_package()
