cmake_minimum_required(VERSION 3.16)
project(spot_description)

find_package(ament_cmake REQUIRED)

install(DIRECTORY meshes robots urdfs params launch DESTINATION share/${PROJECT_NAME})

ament_package()
