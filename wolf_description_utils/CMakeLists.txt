cmake_minimum_required(VERSION 3.16)
project(wolf_description_utils)

find_package(ament_cmake REQUIRED)
find_package(gz_sim_vendor REQUIRED)
find_package(gz_plugin_vendor REQUIRED)
find_package(gz-sim8 REQUIRED)
find_package(gz-plugin2 REQUIRED COMPONENTS register)

add_library(wolf_joint_position_reset_system SHARED src/joint_position_reset_system.cpp)
target_compile_features(wolf_joint_position_reset_system PUBLIC cxx_std_17)
target_link_libraries(wolf_joint_position_reset_system gz-sim8::gz-sim8 gz-plugin2::register)

install(TARGETS wolf_joint_position_reset_system LIBRARY DESTINATION lib)
install(DIRECTORY launch urdfs worlds DESTINATION share/${PROJECT_NAME}
  PATTERN "__pycache__" EXCLUDE PATTERN "*.pyc" EXCLUDE)
install(PROGRAMS
  scripts/ros2/go0 scripts/ros2/description_loader scripts/ros2/gz_world
  scripts/create_urdf_model.sh scripts/create_gazebo_model.sh
  DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_description_tools test/test_description_tools.py)
endif()
ament_package()
