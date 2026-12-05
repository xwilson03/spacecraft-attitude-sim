find_package(Eigen3 REQUIRED)
find_package(rclcpp REQUIRED)

add_executable(${PROJECT_NAME}
    main.cpp
)
target_link_libraries(${PROJECT_NAME}
    PRIVATE
        Eigen3::Eigen
        rclcpp::rclcpp
        adcs_msgs::adcs_msgs__rosidl_typesupport_cpp
        pdcontroller
)

install(
    TARGETS ${PROJECT_NAME}
    DESTINATION ${CMAKE_INSTALL_LIBDIR}/${PROJECT_NAME}
)
