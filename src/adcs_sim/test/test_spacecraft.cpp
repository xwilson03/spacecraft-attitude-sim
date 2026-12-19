#include <Eigen/Dense>
#include <array>
#include <gtest/gtest.h>

import adcs.Spacecraft;

using adcs::Spacecraft;
using Eigen::Vector3f;

struct ConfiguredSpacecraft : testing::Test {

    static constexpr float rotationalInertiaKgM2 = 0.5f;

    static constexpr float wheelMaxVoltageV      = 10.0f;
    static constexpr float wheelMaxCurrentA      = 100.0f;
    static constexpr float wheelResistanceOhm    = 2.0f;
    static constexpr float wheelMotorConstantNmA = 4.0f;

    static constexpr float magtorqueMaxVoltageV      = 10.0f;
    static constexpr float magtorqueResistanceOhm    = 2.0f;
    static constexpr float magtorqueInductanceH      = 1.0f;
    static constexpr float magtorqueDipolePerAmpAm2A = 3.0f;

    Spacecraft craft;

    const std::array<unsigned, 3> axes = {
        0u,
        1u,
        2u,
    };

    const std::array<decltype(&craft.rWheelX()), 3> wheels = {
        &craft.rWheelX(),
        &craft.rWheelY(),
        &craft.rWheelZ(),
    };

    const std::array<decltype(&craft.magtorqueX()), 3> magtorques = {
        &craft.magtorqueX(),
        &craft.magtorqueY(),
        &craft.magtorqueZ(),
    };

    void SetUp () override {
        for (const unsigned axis : axes) {
            wheels[axis]->setRotationalInertia(axis, rotationalInertiaKgM2);
            wheels[axis]->actuator().setMaxVoltage(wheelMaxVoltageV);
            wheels[axis]->actuator().setMaxCurrent(wheelMaxCurrentA);
            wheels[axis]->actuator().setResistance(wheelResistanceOhm);
            wheels[axis]->actuator().setMotorConstant(wheelMotorConstantNmA);

            magtorques[axis]->setMaxVoltage(magtorqueMaxVoltageV);
            magtorques[axis]->setResistance(magtorqueResistanceOhm);
            magtorques[axis]->setInductance(magtorqueInductanceH);
            magtorques[axis]->setDipolePerAmp(magtorqueDipolePerAmpAm2A);
        }
    }
};

struct ConfiguredSpacecraftAxis : ConfiguredSpacecraft, testing::WithParamInterface<unsigned> {};

TEST (Spacecraft, DefaultsToZero) {

    const Spacecraft craft;

    EXPECT_EQ(craft.earthFieldCraft(), Vector3f::Zero());
    EXPECT_EQ(craft.angularVelocity(), Vector3f::Zero());

    for (const auto* wheel : { &craft.rWheelX(), &craft.rWheelY(), &craft.rWheelZ() }) {
        EXPECT_FLOAT_EQ(wheel->rotationalInertia(), 0.0f);
        EXPECT_EQ(wheel->rigidbody().angularVelocity(), Vector3f::Zero());
    }

    for (const auto* magtorque : { &craft.magtorqueX(), &craft.magtorqueY(), &craft.magtorqueZ() }) {
        EXPECT_FLOAT_EQ(magtorque->voltage(), 0.0f);
        EXPECT_FLOAT_EQ(magtorque->current(), 0.0f);
    }
}

TEST_F (ConfiguredSpacecraft, Setters) {

    const Vector3f earthFieldT = Vector3f(1.0f, 2.0f, 3.0f);

    craft.setEarthFieldCraft(earthFieldT);
    EXPECT_EQ(craft.earthFieldCraft(), earthFieldT);

    for (const auto* wheel : wheels) {
        EXPECT_FLOAT_EQ(wheel->rotationalInertia(), rotationalInertiaKgM2);
        EXPECT_FLOAT_EQ(wheel->actuator().maxVoltage(), wheelMaxVoltageV);
        EXPECT_FLOAT_EQ(wheel->actuator().maxCurrent(), wheelMaxCurrentA);
        EXPECT_FLOAT_EQ(wheel->actuator().resistance(), wheelResistanceOhm);
        EXPECT_FLOAT_EQ(wheel->actuator().motorConstant(), wheelMotorConstantNmA);
    }

    for (const auto* magtorque : magtorques) {
        EXPECT_FLOAT_EQ(magtorque->maxVoltage(), magtorqueMaxVoltageV);
        EXPECT_FLOAT_EQ(magtorque->resistance(), magtorqueResistanceOhm);
        EXPECT_FLOAT_EQ(magtorque->inductance(), magtorqueInductanceH);
        EXPECT_FLOAT_EQ(magtorque->dipolePerAmp(), magtorqueDipolePerAmpAm2A);
    }
}

TEST_F (ConfiguredSpacecraft, ConstAccessorsReferenceSameMembers) {

    const Spacecraft& constCraft = craft;

    EXPECT_EQ(&constCraft.rWheelX(), &craft.rWheelX());
    EXPECT_EQ(&constCraft.rWheelY(), &craft.rWheelY());
    EXPECT_EQ(&constCraft.rWheelZ(), &craft.rWheelZ());

    EXPECT_EQ(&constCraft.magtorqueX(), &craft.magtorqueX());
    EXPECT_EQ(&constCraft.magtorqueY(), &craft.magtorqueY());
    EXPECT_EQ(&constCraft.magtorqueZ(), &craft.magtorqueZ());
}

TEST_F (ConfiguredSpacecraft, DeltaTimeZeroPreservesState) {

    const float voltageV         = 5.0f;
    const float deltaTimeS       = 0.0f;
    const float warmupDeltaTimeS = 0.01f;

    craft.rWheelX().actuator().setVoltage(voltageV);
    craft.step(warmupDeltaTimeS);

    const Vector3f initialCraftVelocityRadS = craft.angularVelocity();
    const Vector3f initialWheelVelocityRadS = craft.rWheelX().rigidbody().angularVelocity();
    craft.step(deltaTimeS);

    const Vector3f craftVelocityRadS = craft.angularVelocity();
    const Vector3f wheelVelocityRadS = craft.rWheelX().rigidbody().angularVelocity();

    EXPECT_EQ(craftVelocityRadS, initialCraftVelocityRadS);
    EXPECT_EQ(wheelVelocityRadS, initialWheelVelocityRadS);
}

TEST_F (ConfiguredSpacecraft, IdleCraftStaysAtRest) {

    const Vector3f earthFieldT = Vector3f(1.0f, 2.0f, 3.0f);
    const float    deltaTimeS  = 0.01f;
    const int      stepCount   = 10;

    craft.setEarthFieldCraft(earthFieldT);
    for (int i = 0; i < stepCount; ++i) craft.step(deltaTimeS);

    EXPECT_EQ(craft.angularVelocity(), Vector3f::Zero());
}

TEST_P (ConfiguredSpacecraftAxis, WheelSpinUpCounterRotatesCraft) {

    const unsigned axis       = GetParam();
    auto&          wheel      = *wheels[axis];
    const float    voltageV   = 5.0f;
    const float    deltaTimeS = 0.01f;
    const int      stepCount  = 20;

    wheel.actuator().setVoltage(voltageV);
    for (int i = 0; i < stepCount; ++i) craft.step(deltaTimeS);

    const Vector3f wheelVelocityRadS = wheel.rigidbody().angularVelocity();
    const Vector3f wheelMomentumNmS  = wheel.rigidbody().angularMomentum();
    const Vector3f craftVelocityRadS = craft.angularVelocity();
    const Vector3f craftMomentumNmS  = craft.angularMomentum();

    const float tolerance = 1e-3f;
    EXPECT_GT(wheelVelocityRadS(axis), 0.0f);
    EXPECT_LT(craftVelocityRadS(axis), 0.0f);
    EXPECT_NEAR(craftMomentumNmS(axis) + wheelMomentumNmS(axis), 0.0f, tolerance);
}

TEST_P (ConfiguredSpacecraftAxis, MagnetorquerInEarthFieldTorquesCraft) {

    const unsigned axis        = GetParam();
    auto&          magtorque   = *magtorques[axis];
    const Vector3f earthFieldT = Vector3f(1.0f, 2.0f, 3.0f);
    const float    dipoleAm2   = 5.0f;
    const float    deltaTimeS  = 0.01f;
    const int      stepCount   = 20;

    craft.setEarthFieldCraft(earthFieldT);
    magtorque.setDipole(dipoleAm2);
    for (int i = 0; i < stepCount; ++i) craft.step(deltaTimeS);

    const Vector3f craftVelocityRadS = craft.angularVelocity();

    const Vector3f expectedDirection = Vector3f::Unit(axis).cross(earthFieldT);
    EXPECT_GT(craftVelocityRadS.dot(expectedDirection), 0.0f);
}

INSTANTIATE_TEST_SUITE_P(Axes, ConfiguredSpacecraftAxis, testing::Values(0u, 1u, 2u));
