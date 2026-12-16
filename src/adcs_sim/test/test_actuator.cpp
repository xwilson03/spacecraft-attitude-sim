#include <cmath>
#include <gtest/gtest.h>
#include <sstream>
#include <string>

import adcs.Actuator;

using adcs::Actuator;

struct ConfiguredActuator : testing::Test {

    static constexpr float maxVoltageV      = 10.0f;
    static constexpr float maxCurrentA      = 100.0f;
    static constexpr float resistanceOhm    = 2.0f;
    static constexpr float motorConstantNmA = 4.0f;

    Actuator actuator;

    void SetUp () override {
        actuator.setMaxVoltage(maxVoltageV);
        actuator.setMaxCurrent(maxCurrentA);
        actuator.setResistance(resistanceOhm);
        actuator.setMotorConstant(motorConstantNmA);
    }
};

TEST (Actuator, DefaultsToZero) {

    const Actuator actuator;

    EXPECT_FLOAT_EQ(actuator.maxVoltage(), 0.0f);
    EXPECT_FLOAT_EQ(actuator.maxCurrent(), 0.0f);
    EXPECT_FLOAT_EQ(actuator.resistance(), 0.0f);
    EXPECT_FLOAT_EQ(actuator.motorConstant(), 0.0f);
    EXPECT_FLOAT_EQ(actuator.voltage(), 0.0f);
}

TEST_F (ConfiguredActuator, Setters) {

    EXPECT_FLOAT_EQ(actuator.maxVoltage(), maxVoltageV);
    EXPECT_FLOAT_EQ(actuator.maxCurrent(), maxCurrentA);
    EXPECT_FLOAT_EQ(actuator.resistance(), resistanceOhm);
    EXPECT_FLOAT_EQ(actuator.motorConstant(), motorConstantNmA);

    actuator.setVoltage(maxVoltageV);
    EXPECT_FLOAT_EQ(actuator.voltage(), maxVoltageV);
}

TEST_F (ConfiguredActuator, VoltageIsClamped) {

    const float safeVoltageV     = 5.0f;
    const float aboveMaxVoltageV = 50.0f;
    const float belowMinVoltageV = -50.0f;

    actuator.setVoltage(safeVoltageV);
    EXPECT_FLOAT_EQ(actuator.voltage(), safeVoltageV);

    actuator.setVoltage(aboveMaxVoltageV);
    EXPECT_FLOAT_EQ(actuator.voltage(), maxVoltageV);

    actuator.setVoltage(belowMinVoltageV);
    EXPECT_FLOAT_EQ(actuator.voltage(), -maxVoltageV);
}

TEST_F (ConfiguredActuator, DeltaTimeZeroProducesNoImpulse) {

    const float voltageV       = 5.0f;
    const float startSpeedRadS = 1.0f;
    const float inertiaKgM2    = 2.0f;
    const float deltaTimeS     = 0.0f;

    actuator.setVoltage(voltageV);
    const float impulseNmS = actuator.step(deltaTimeS, startSpeedRadS, inertiaKgM2);

    const float expectedImpulseNmS = 0.0f;
    EXPECT_FLOAT_EQ(impulseNmS, expectedImpulseNmS);
}

TEST_F (ConfiguredActuator, StepFollowsFirstOrderResponse) {

    const float voltageV       = 5.0f;
    const float startSpeedRadS = 0.0f;
    const float inertiaKgM2    = 2.0f;
    const float deltaTimeS     = 0.1f;

    const float targetSpeedRadS = voltageV / motorConstantNmA;
    const float errorRadS       = targetSpeedRadS - startSpeedRadS;
    const float timeConstantS   = resistanceOhm * inertiaKgM2 / (motorConstantNmA * motorConstantNmA);

    actuator.setVoltage(voltageV);
    const float impulseNmS = actuator.step(deltaTimeS, startSpeedRadS, inertiaKgM2);

    const float expectedImpulseNmS = inertiaKgM2 * errorRadS * -std::expm1(-deltaTimeS / timeConstantS);
    const float tolerance          = 1e-5f;
    EXPECT_NEAR(impulseNmS, expectedImpulseNmS, tolerance);
}

TEST_F (ConfiguredActuator, StepDirectionFollowsVoltage) {

    const float voltageV       = 5.0f;
    const float startSpeedRadS = 0.0f;
    const float inertiaKgM2    = 2.0f;
    const float deltaTimeS     = 0.1f;

    // positive voltage accelerates
    actuator.setVoltage(voltageV);
    const float positiveImpulseNmS = actuator.step(deltaTimeS, startSpeedRadS, inertiaKgM2);

    EXPECT_GT(positiveImpulseNmS, 0.0f);

    // negative voltage decelerates
    actuator.setVoltage(-voltageV);
    const float negativeImpulseNmS = actuator.step(deltaTimeS, startSpeedRadS, inertiaKgM2);

    EXPECT_LT(negativeImpulseNmS, 0.0f);
}

TEST_F (ConfiguredActuator, NoImpulseAtTargetSpeed) {

    const float voltageV        = 5.0f;
    const float targetSpeedRadS = voltageV / motorConstantNmA;
    const float inertiaKgM2     = 2.0f;
    const float deltaTimeS      = 0.1f;

    actuator.setVoltage(voltageV);
    const float impulseNmS = actuator.step(deltaTimeS, targetSpeedRadS, inertiaKgM2);

    const float expectedImpulseNmS = 0.0f;
    const float tolerance          = 1e-6f;
    EXPECT_NEAR(impulseNmS, expectedImpulseNmS, tolerance);
}

TEST_F (ConfiguredActuator, CurrentLimitsImpulse) {

    const float limitedMaxCurrentA = 0.1f;
    const float startSpeedRadS     = 0.0f;
    const float inertiaKgM2        = 2.0f;
    const float deltaTimeS         = 0.1f;

    const float maxTorqueNm        = motorConstantNmA * limitedMaxCurrentA;
    const float expectedImpulseNmS = maxTorqueNm * deltaTimeS;
    const float tolerance          = 1e-6f;

    actuator.setMaxCurrent(limitedMaxCurrentA);

    // positive limit
    actuator.setVoltage(maxVoltageV);
    const float positiveImpulseNmS = actuator.step(deltaTimeS, startSpeedRadS, inertiaKgM2);

    EXPECT_NEAR(positiveImpulseNmS, expectedImpulseNmS, tolerance);

    // negative limit
    actuator.setVoltage(-maxVoltageV);
    const float negativeImpulseNmS = actuator.step(deltaTimeS, startSpeedRadS, inertiaKgM2);

    EXPECT_NEAR(negativeImpulseNmS, -expectedImpulseNmS, tolerance);
}

TEST_F (ConfiguredActuator, StreamOutput) {

    const float voltageV = 5.0f;

    actuator.setVoltage(voltageV);
    std::ostringstream out;
    out << actuator;

    const std::string expected = "Max Voltage: 10\nMax Current: 100\nResistance: "
                                 "2\nMotor Constant: 4\nVoltage: 5";
    EXPECT_EQ(out.str(), expected);
}
