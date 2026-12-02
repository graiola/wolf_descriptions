cmake_minimum_required(VERSION 3.16)
project(sensors_description)

find_package(ament_cmake REQUIRED)

install(DIRECTORY urdfs meshes DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_depth_camera_contract test/test_depth_camera_contract.py)
  ament_add_pytest_test(test_rgb_camera_contract test/test_rgb_camera_contract.py)
endif()

ament_package()
