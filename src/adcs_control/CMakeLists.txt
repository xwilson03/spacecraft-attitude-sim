cmake_minimum_required(VERSION 3.29)
project(adcs_control)

find_package(adcs_cmake REQUIRED)

find_package(adcs_msgs REQUIRED)
find_package(ament_cmake REQUIRED)

add_subdirectory(lib)
add_subdirectory(app)

if(BUILD_TESTING)
  add_subdirectory(test)
endif()

ament_package()
