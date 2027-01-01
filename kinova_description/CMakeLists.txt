cmake_minimum_required(VERSION 3.16)
project(kinova_description)

find_package(ament_cmake REQUIRED)

install(DIRECTORY urdf launch meshes DESTINATION share/${PROJECT_NAME})

# Gazebo resolves converted package:// mesh URIs as model://<package>/...
ament_environment_hooks("${CMAKE_CURRENT_SOURCE_DIR}/env-hooks/gz_sim_resource_path.dsv")

ament_package()
