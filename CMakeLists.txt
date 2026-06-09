cmake_minimum_required(VERSION 3.8)
project(robot_pointcloud)

find_package(ament_cmake REQUIRED)

# Paquete solo de recursos (launch / urdf / rviz / config): instalamos carpetas.
install(
  DIRECTORY launch urdf rviz config
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
