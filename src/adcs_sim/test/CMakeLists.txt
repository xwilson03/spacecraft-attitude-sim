find_package(ament_cmake_gtest REQUIRED)
find_package(Eigen3 REQUIRED)

ament_add_gtest(test_actuator test_actuator.cpp)
target_link_libraries(test_actuator
    actuator
)

ament_add_gtest(test_magnetorquer test_magnetorquer.cpp)
target_link_libraries(test_magnetorquer
    magnetorquer
    Eigen3::Eigen
)

ament_add_gtest(test_reactionwheel test_reactionwheel.cpp)
target_link_libraries(test_reactionwheel
    reactionwheel
    Eigen3::Eigen
)

ament_add_gtest(test_rigidbody test_rigidbody.cpp)
target_link_libraries(test_rigidbody
    rigidbody
    Eigen3::Eigen
)

ament_add_gtest(test_spacecraft test_spacecraft.cpp)
target_link_libraries(test_spacecraft
    spacecraft
    Eigen3::Eigen
)

ament_add_gtest(test_transform test_transform.cpp)
target_link_libraries(test_transform
    transform
    Eigen3::Eigen
)

ament_add_gtest(test_msg_helpers test_msg_helpers.cpp)
target_link_libraries(test_msg_helpers
    msg_helpers
)
