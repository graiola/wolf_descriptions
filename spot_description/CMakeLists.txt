cmake_minimum_required(VERSION 3.16)
project(spot_description)

find_package(ament_cmake REQUIRED)

install(DIRECTORY meshes robots urdfs params launch DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_spot_description test/test_spot_description.py TIMEOUT 60)
endif()

ament_package()
