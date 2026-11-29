cmake_minimum_required(VERSION 3.8)
project(ros2_car_description)
find_package(ament_cmake REQUIRED)
install(DIRECTORY urdf worlds meshes models DESTINATION share/${PROJECT_NAME})
# Lets Gazebo find package://ros2_car_description/meshes/... and model://<name> files.
ament_environment_hooks("${CMAKE_CURRENT_SOURCE_DIR}/hooks/gz_resource_path.dsv.in")
ament_package()
