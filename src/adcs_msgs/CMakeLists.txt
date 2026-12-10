cmake_minimum_required(VERSION 3.29)
project(adcs_msgs)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)

find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
    "msg/Actuator.msg"
    "msg/AttitudeCmd.msg"
    "msg/ControlGoal.msg"
    "msg/Magnetorquer.msg"
    "msg/ReactionWheel.msg"
    "msg/Rigidbody.msg"
    "msg/Spacecraft.msg"
    "msg/Transform.msg"
    DEPENDENCIES
        geometry_msgs
        sensor_msgs
)

ament_package()
