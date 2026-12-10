cmake_minimum_required(VERSION 3.8)
project(velodyne_gazebo_plugins)

find_package(ament_cmake REQUIRED)
find_package(gazebo_dev REQUIRED)
find_package(gazebo_ros REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_library(RAY_PLUGIN_LIBRARY RayPlugin
  PATHS ${GAZEBO_LIBRARY_DIRS}
        /usr/lib/${CMAKE_LIBRARY_ARCHITECTURE}/gazebo-11/plugins
  REQUIRED)

add_library(gazebo_ros_velodyne_laser SHARED
  src/GazeboRosVelodyneLaser.cpp)
target_compile_features(gazebo_ros_velodyne_laser PUBLIC cxx_std_17)
target_include_directories(gazebo_ros_velodyne_laser PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(gazebo_ros_velodyne_laser
  gazebo_dev gazebo_ros rclcpp sensor_msgs)
target_link_libraries(gazebo_ros_velodyne_laser ${GAZEBO_LIBRARIES} ${RAY_PLUGIN_LIBRARY})

install(TARGETS gazebo_ros_velodyne_laser
  LIBRARY DESTINATION lib)
install(DIRECTORY include/
  DESTINATION include)

ament_export_include_directories(include)
ament_export_dependencies(gazebo_dev gazebo_ros rclcpp sensor_msgs)
ament_package()
