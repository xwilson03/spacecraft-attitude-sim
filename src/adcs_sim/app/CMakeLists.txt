find_package(Eigen3 3.4 REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rosgraph_msgs REQUIRED)

add_executable(${PROJECT_NAME}
    main.cpp
)
target_link_libraries(${PROJECT_NAME}
    PRIVATE
        Eigen3::Eigen
        msg_helpers
        rclcpp::rclcpp
        ${rosgraph_msgs_TARGETS}
        spacecraft
        transform
)

install(
    TARGETS ${PROJECT_NAME}
    DESTINATION ${CMAKE_INSTALL_LIBDIR}/${PROJECT_NAME}
)
