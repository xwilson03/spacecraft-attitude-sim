find_package(ament_cmake_gtest REQUIRED)
find_package(Eigen3 REQUIRED)

ament_add_gtest(test_pdcontroller test_pdcontroller.cpp)
target_link_libraries(test_pdcontroller
    pdcontroller
    Eigen3::Eigen
)
