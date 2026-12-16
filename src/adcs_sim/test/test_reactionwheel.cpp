#include <Eigen/Dense>
#include <gtest/gtest.h>
#include <sstream>
#include <string>

import adcs.ReactionWheel;

using adcs::ReactionWheel;
using Eigen::Vector3f;

struct ConfiguredReactionWheel : testing::TestWithParam<unsigned> {

    static constexpr float rotationalInertiaKgM2 = 0.5f;
    static constexpr float maxVoltageV           = 10.0f;
    static constexpr float maxCurrentA           = 100.0f;
    static constexpr float resistanceOhm         = 2.0f;
    static constexpr float motorConstantNmA      = 4.0f;

    unsigned      axis = 0u;
    ReactionWheel wheel;

    void SetUp () override {
        axis = GetParam();

        wheel.setRotationalInertia(axis, rotationalInertiaKgM2);
        wheel.actuator().setMaxVoltage(maxVoltageV);
        wheel.actuator().setMaxCurrent(maxCurrentA);
        wheel.actuator().setResistance(resistanceOhm);
        wheel.actuator().setMotorConstant(motorConstantNmA);
    }
};

TEST (ReactionWheel, DefaultsToZero) {

    const ReactionWheel wheel;

    EXPECT_FLOAT_EQ(wheel.rotationalInertia(), 0.0f);
    EXPECT_EQ(wheel.axis(), 0u);
}

TEST_P (ConfiguredReactionWheel, Setters) {

    const Vector3f inertiaKgM2 = wheel.rigidbody().rotationalInertia();

    EXPECT_EQ(wheel.axis(), axis);
    EXPECT_FLOAT_EQ(wheel.rotationalInertia(), rotationalInertiaKgM2);
    EXPECT_FLOAT_EQ(inertiaKgM2(axis), rotationalInertiaKgM2);
    EXPECT_FLOAT_EQ(wheel.actuator().maxVoltage(), maxVoltageV);
    EXPECT_FLOAT_EQ(wheel.actuator().maxCurrent(), maxCurrentA);
    EXPECT_FLOAT_EQ(wheel.actuator().resistance(), resistanceOhm);
    EXPECT_FLOAT_EQ(wheel.actuator().motorConstant(), motorConstantNmA);
}

TEST_P (ConfiguredReactionWheel, DeltaTimeZeroPreservesState) {

    const float voltageV         = 5.0f;
    const float deltaTimeS       = 0.0f;
    const float warmupDeltaTimeS = 0.1f;

    wheel.actuator().setVoltage(voltageV);
    wheel.step(warmupDeltaTimeS);

    const Vector3f initialAngularVelocityRadS = wheel.rigidbody().angularVelocity();
    wheel.step(deltaTimeS);

    const Vector3f angularVelocityRadS = wheel.rigidbody().angularVelocity();
    EXPECT_EQ(angularVelocityRadS, initialAngularVelocityRadS);
}

TEST_P (ConfiguredReactionWheel, VoltageSpinsUpAboutAxis) {

    const float voltageV   = 5.0f;
    const float deltaTimeS = 0.01f;
    const int   stepCount  = 10;

    wheel.actuator().setVoltage(voltageV);
    for (int i = 0; i < stepCount; ++i) wheel.step(deltaTimeS);
    const Vector3f angularVelocityRadS = wheel.rigidbody().angularVelocity();

    const float tolerance = 1e-6f;
    for (unsigned i = 0; i < 3; ++i)
        if (i != axis) EXPECT_NEAR(angularVelocityRadS(i), 0.0f, tolerance);
        else EXPECT_GT(angularVelocityRadS(axis), 0.0f);
}

TEST_P (ConfiguredReactionWheel, SpeedConvergesToTargetSpeed) {

    const float voltageV   = 5.0f;
    const float deltaTimeS = 0.01f;
    const int   stepCount  = 2000;

    wheel.actuator().setVoltage(voltageV);
    for (int i = 0; i < stepCount; ++i) wheel.step(deltaTimeS);
    const float speedRadS = wheel.rigidbody().angularVelocity()(axis);

    const float expectedSpeedRadS = voltageV / motorConstantNmA;
    const float tolerance         = 1e-2f;
    EXPECT_NEAR(speedRadS, expectedSpeedRadS, tolerance);
}

TEST_P (ConfiguredReactionWheel, StreamOutput) {

    std::ostringstream out;
    out << wheel;
    const std::string output = out.str();

    EXPECT_NE(output.find("Rotational Inertia: 0.5"), std::string::npos);
    EXPECT_NE(output.find("Rigidbody:"), std::string::npos);
    EXPECT_NE(output.find("Actuator:"), std::string::npos);
}

INSTANTIATE_TEST_SUITE_P(Axes, ConfiguredReactionWheel, testing::Values(0u, 1u, 2u));
