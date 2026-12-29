cmake_minimum_required(VERSION 3.8)
project(mbot_gazebo_plugins)

find_package(ament_cmake REQUIRED)
find_package(gazebo_dev REQUIRED)
find_package(gazebo_ros REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(tf2_ros REQUIRED)

add_library(gazebo_ros_mecanum_drive SHARED
  src/GazeboRosMecanumDrive.cpp)
target_compile_features(gazebo_ros_mecanum_drive PUBLIC cxx_std_17)
target_include_directories(gazebo_ros_mecanum_drive PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(gazebo_ros_mecanum_drive
  gazebo_dev gazebo_ros geometry_msgs nav_msgs rclcpp tf2_ros)
target_link_libraries(gazebo_ros_mecanum_drive ${GAZEBO_LIBRARIES})

install(TARGETS gazebo_ros_mecanum_drive
  LIBRARY DESTINATION lib)
install(DIRECTORY include/
  DESTINATION include)

ament_export_include_directories(include)
ament_export_dependencies(gazebo_dev gazebo_ros geometry_msgs nav_msgs rclcpp tf2_ros)
ament_package()
