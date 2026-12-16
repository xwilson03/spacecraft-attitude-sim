#include <Eigen/Dense>
#include <adcs_msgs/msg/magnetorquer.hpp>
#include <adcs_msgs/msg/reaction_wheel.hpp>
#include <adcs_msgs/msg/rigidbody.hpp>
#include <adcs_msgs/msg/transform.hpp>
#include <geometry_msgs/msg/quaternion.hpp>
#include <geometry_msgs/msg/vector3.hpp>
#include <gtest/gtest.h>
#include <sensor_msgs/msg/magnetic_field.hpp>

import adcs.MsgHelpers;
import adcs.Magnetorquer;
import adcs.ReactionWheel;
import adcs.Rigidbody;
import adcs.Transform;

using Eigen::AngleAxisf;
using Eigen::Quaternionf;
using Eigen::Vector3f;

struct MsgHelpersTest : testing::Test {

    static constexpr float maxVoltageV      = 10.0f;
    static constexpr float resistanceOhm    = 2.0f;
    static constexpr float inductanceH      = 1.0f;
    static constexpr float dipolePerAmpAm2A = 3.0f;

    const Vector3f    positionM           = Vector3f(1.0f, 2.0f, 3.0f);
    const Vector3f    scale               = Vector3f(4.0f, 5.0f, 6.0f);
    const Vector3f    angularVelocityRadS = Vector3f(4.0f, 5.0f, 6.0f);
    const Quaternionf rotation            = Quaternionf(AngleAxisf(0.5f, Vector3f::UnitZ()));

    adcs::Magnetorquer magnetorquer;
    adcs::Transform    transform;
    adcs::Rigidbody    body;

    void SetUp () override {

        magnetorquer.setMaxVoltage(maxVoltageV);
        magnetorquer.setResistance(resistanceOhm);
        magnetorquer.setInductance(inductanceH);
        magnetorquer.setDipolePerAmp(dipolePerAmpAm2A);

        transform.setPosition(positionM);
        transform.setScale(scale);
        transform.setRotation(rotation);

        body.setPosition(positionM);
        body.setAngularVelocity(angularVelocityRadS);
    }
};

struct MsgHelpersAxisTest : testing::TestWithParam<unsigned> {

    static constexpr float maxVoltageV           = 10.0f;
    static constexpr float rotationalInertiaKgM2 = 0.5f;

    adcs::ReactionWheel wheel;

    void SetUp () override {
        wheel.setRotationalInertia(GetParam(), rotationalInertiaKgM2);
        wheel.actuator().setMaxVoltage(maxVoltageV);
    }
};

TEST_F (MsgHelpersTest, Vector3) {

    geometry_msgs::msg::Vector3 msg;
    adcs::toMsg(positionM, msg);

    EXPECT_FLOAT_EQ(msg.x, positionM.x());
    EXPECT_FLOAT_EQ(msg.y, positionM.y());
    EXPECT_FLOAT_EQ(msg.z, positionM.z());
}

TEST_F (MsgHelpersTest, Quaternion) {

    geometry_msgs::msg::Quaternion msg;
    adcs::toMsg(rotation, msg);

    EXPECT_FLOAT_EQ(msg.w, rotation.w());
    EXPECT_FLOAT_EQ(msg.x, rotation.x());
    EXPECT_FLOAT_EQ(msg.y, rotation.y());
    EXPECT_FLOAT_EQ(msg.z, rotation.z());
}

TEST_F (MsgHelpersTest, MagneticField) {

    sensor_msgs::msg::MagneticField msg;
    adcs::toMsg(positionM, msg);

    EXPECT_FLOAT_EQ(msg.magnetic_field.x, positionM.x());
    EXPECT_FLOAT_EQ(msg.magnetic_field.y, positionM.y());
    EXPECT_FLOAT_EQ(msg.magnetic_field.z, positionM.z());
}

TEST_F (MsgHelpersTest, Magnetorquer) {

    const float dipoleAm2  = 3.0f;
    const float deltaTimeS = 0.1f;

    magnetorquer.setDipole(dipoleAm2);
    magnetorquer.step(deltaTimeS);

    adcs_msgs::msg::Magnetorquer msg;
    adcs::toMsg(magnetorquer, msg);

    EXPECT_FLOAT_EQ(msg.voltage, magnetorquer.voltage());
    EXPECT_FLOAT_EQ(msg.current, magnetorquer.current());
}

TEST_F (MsgHelpersTest, Transform) {

    adcs_msgs::msg::Transform msg;
    adcs::toMsg(transform, msg);

    EXPECT_FLOAT_EQ(msg.position.x, positionM.x());
    EXPECT_FLOAT_EQ(msg.position.y, positionM.y());
    EXPECT_FLOAT_EQ(msg.position.z, positionM.z());
    EXPECT_FLOAT_EQ(msg.rotation.w, rotation.w());
    EXPECT_FLOAT_EQ(msg.rotation.x, rotation.x());
    EXPECT_FLOAT_EQ(msg.rotation.y, rotation.y());
    EXPECT_FLOAT_EQ(msg.rotation.z, rotation.z());
    EXPECT_FLOAT_EQ(msg.scale.x, scale.x());
    EXPECT_FLOAT_EQ(msg.scale.y, scale.y());
    EXPECT_FLOAT_EQ(msg.scale.z, scale.z());
}

TEST_F (MsgHelpersTest, Rigidbody) {

    adcs_msgs::msg::Rigidbody msg;
    adcs::toMsg(body, msg);

    EXPECT_FLOAT_EQ(msg.transform.position.x, positionM.x());
    EXPECT_FLOAT_EQ(msg.transform.position.y, positionM.y());
    EXPECT_FLOAT_EQ(msg.transform.position.z, positionM.z());
    EXPECT_FLOAT_EQ(msg.angular_velocity.x, angularVelocityRadS.x());
    EXPECT_FLOAT_EQ(msg.angular_velocity.y, angularVelocityRadS.y());
    EXPECT_FLOAT_EQ(msg.angular_velocity.z, angularVelocityRadS.z());
}

TEST_P (MsgHelpersAxisTest, ReactionWheel) {

    const unsigned axis     = GetParam();
    const float    voltageV = 5.0f;
    const float    spinRadS = 7.0f;

    Vector3f angularVelocityRadS = Vector3f::Zero();
    angularVelocityRadS(axis)    = spinRadS;

    wheel.actuator().setVoltage(voltageV);
    wheel.rigidbody().setAngularVelocity(angularVelocityRadS);

    adcs_msgs::msg::ReactionWheel msg;
    adcs::toMsg(wheel, msg);

    EXPECT_FLOAT_EQ(msg.angular_velocity, spinRadS);
    EXPECT_FLOAT_EQ(msg.voltage, voltageV);
}

INSTANTIATE_TEST_SUITE_P(Axes, MsgHelpersAxisTest, testing::Values(0u, 1u, 2u));
