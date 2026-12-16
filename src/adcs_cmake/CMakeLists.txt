cmake_minimum_required(VERSION 3.29)
project(adcs_cmake)

find_package(ament_cmake REQUIRED)

ament_package(CONFIG_EXTRAS cmake/adcs_cmake-extras.cmake)
