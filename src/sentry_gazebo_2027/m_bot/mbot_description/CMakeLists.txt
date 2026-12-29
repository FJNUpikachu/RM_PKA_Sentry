cmake_minimum_required(VERSION 3.8)
project(mbot_description)

find_package(ament_cmake REQUIRED)

install(FILES
  urdf/mbot_classic.urdf.xacro
  urdf/sentry_classic.urdf.xacro
  DESTINATION share/${PROJECT_NAME}/urdf)
install(FILES urdf/xacro/mbot_base.xacro
  DESTINATION share/${PROJECT_NAME}/urdf/xacro)
install(FILES mbot_classic.sdf
  DESTINATION share/${PROJECT_NAME})
install(DIRECTORY sentry
  DESTINATION share/${PROJECT_NAME})

ament_package()
