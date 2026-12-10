cmake_minimum_required(VERSION 3.8)
project(mbot_gazebo)

find_package(ament_cmake REQUIRED)

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME})
install(FILES worlds/mbot_empty.world
  DESTINATION share/${PROJECT_NAME}/worlds)

ament_package()
