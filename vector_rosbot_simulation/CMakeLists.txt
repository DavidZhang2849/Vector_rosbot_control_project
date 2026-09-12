cmake_minimum_required(VERSION 3.8)
project(vector_rosbot_simulation)

find_package(ament_cmake REQUIRED)
find_package(ignition-gazebo6 REQUIRED)
find_package(ignition-plugin1 REQUIRED COMPONENTS register)
find_package(ignition-common4 REQUIRED COMPONENTS graphics)

add_library(vector_obstacle_scan SHARED src/obstacle_scan.cpp)
target_compile_features(vector_obstacle_scan PRIVATE cxx_std_17)
target_compile_options(vector_obstacle_scan PRIVATE -Wall -Wextra -Wpedantic)
target_link_libraries(vector_obstacle_scan
  ignition-gazebo6::ignition-gazebo6
  ignition-plugin1::ignition-plugin1
  ignition-common4::ignition-common4-graphics
)
install(TARGETS vector_obstacle_scan LIBRARY DESTINATION lib)

install(DIRECTORY config launch worlds
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_obstacle_scan test/test_obstacle_scan.cpp TIMEOUT 45)
  target_compile_features(test_obstacle_scan PRIVATE cxx_std_17)
  target_include_directories(test_obstacle_scan PRIVATE src)
  target_compile_definitions(test_obstacle_scan PRIVATE
    OBSTACLE_PLUGIN_PATH="$<TARGET_FILE:vector_obstacle_scan>")
  target_link_libraries(test_obstacle_scan ignition-gazebo6::ignition-gazebo6)
  add_dependencies(test_obstacle_scan vector_obstacle_scan)
endif()

ament_package()
