module;
#include <Eigen/Dense>
#include <adcs_msgs/msg/magnetorquer.hpp>
#include <adcs_msgs/msg/reaction_wheel.hpp>
#include <adcs_msgs/msg/rigidbody.hpp>
#include <adcs_msgs/msg/transform.hpp>
#include <geometry_msgs/msg/quaternion.hpp>
#include <geometry_msgs/msg/vector3.hpp>
#include <sensor_msgs/msg/magnetic_field.hpp>
export module adcs.MsgHelpers;

import adcs.Magnetorquer;
import adcs.ReactionWheel;
import adcs.Rigidbody;
import adcs.Transform;

using Eigen::Quaternionf;
using Eigen::Vector3f;
using adcs::Magnetorquer;
using adcs::ReactionWheel;
using adcs::Rigidbody;
using adcs::Transform;


export namespace adcs {

void toMsg (
    const Vector3f& in,
    geometry_msgs::msg::Vector3& out
) {
    out.x = in.x();
    out.y = in.y();
    out.z = in.z();
}

void toMsg (
    const Quaternionf& in,
    geometry_msgs::msg::Quaternion& out
) {
    out.w = in.w();
    out.x = in.x();
    out.y = in.y();
    out.z = in.z();
}

void toMsg (
    const Magnetorquer& in,
    adcs_msgs::msg::Magnetorquer& out
) {
    out.voltage = in.voltage();
    out.current = in.current();
}

void toMsg (
    const Transform& in,
    adcs_msgs::msg::Transform& out
) {
    toMsg(in.position(), out.position);
    toMsg(in.rotation(), out.rotation);
    toMsg(in.scale(),    out.scale);
}

void toMsg (
    const Rigidbody& in,
    adcs_msgs::msg::Rigidbody& out
) {
    toMsg(static_cast<const Transform&>(in), out.transform);
    toMsg(in.angularVelocity(),              out.angular_velocity);
    toMsg(in.torque(),                       out.torque);
    toMsg(in.rotationalInertia(),            out.rotational_inertia);
}

void toMsg (
    const ReactionWheel& in,
    adcs_msgs::msg::ReactionWheel& out
) {
    out.angular_velocity = in.rigidbody().angularVelocity()(in.axis());
    out.voltage          = in.actuator().voltage();
}

void toMsg (
    const Vector3f& in,
    sensor_msgs::msg::MagneticField& out
) {
    toMsg(in, out.magnetic_field);
}

} // namespace adcs
