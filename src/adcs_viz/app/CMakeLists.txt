find_package(Qt6 COMPONENTS Widgets OpenGLWidgets REQUIRED)
find_package(Eigen3 3.4 REQUIRED NO_MODULE)
find_package(rclcpp REQUIRED)

add_executable(${PROJECT_NAME}
    main.cpp
)
target_link_libraries(${PROJECT_NAME}
    PRIVATE
        Eigen3::Eigen
        Qt6::OpenGLWidgets
        Qt6::Widgets
        adcs_msgs::adcs_msgs__rosidl_typesupport_cpp
        glsimwidget
        rclcpp::rclcpp
)

install(
    TARGETS ${PROJECT_NAME}
    DESTINATION ${CMAKE_INSTALL_LIBDIR}/${PROJECT_NAME}
)
