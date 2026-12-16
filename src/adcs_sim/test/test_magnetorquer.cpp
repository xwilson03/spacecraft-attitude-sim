#include <cmath>
#include <gtest/gtest.h>
#include <sstream>
#include <string>

import adcs.Magnetorquer;

using adcs::Magnetorquer;

struct ConfiguredMagnetorquer : testing::Test {

    static constexpr float maxVoltageV      = 10.0f;
    static constexpr float resistanceOhm    = 2.0f;
    static constexpr float inductanceH      = 1.0f;
    static constexpr float dipolePerAmpAm2A = 3.0f;

    Magnetorquer magnetorquer;

    void SetUp () override {
        magnetorquer.setMaxVoltage(maxVoltageV);
        magnetorquer.setResistance(resistanceOhm);
        magnetorquer.setInductance(inductanceH);
        magnetorquer.setDipolePerAmp(dipolePerAmpAm2A);
    }
};

TEST (Magnetorquer, DefaultsToZero) {

    const Magnetorquer magnetorquer;

    EXPECT_FLOAT_EQ(magnetorquer.maxVoltage(), 0.0f);
    EXPECT_FLOAT_EQ(magnetorquer.resistance(), 0.0f);
    EXPECT_FLOAT_EQ(magnetorquer.inductance(), 0.0f);
    EXPECT_FLOAT_EQ(magnetorquer.dipolePerAmp(), 0.0f);
    EXPECT_FLOAT_EQ(magnetorquer.voltage(), 0.0f);
    EXPECT_FLOAT_EQ(magnetorquer.current(), 0.0f);
}

TEST_F (ConfiguredMagnetorquer, Setters) {

    EXPECT_FLOAT_EQ(magnetorquer.maxVoltage(), maxVoltageV);
    EXPECT_FLOAT_EQ(magnetorquer.resistance(), resistanceOhm);
    EXPECT_FLOAT_EQ(magnetorquer.inductance(), inductanceH);
    EXPECT_FLOAT_EQ(magnetorquer.dipolePerAmp(), dipolePerAmpAm2A);

    magnetorquer.setDipole(maxVoltageV / resistanceOhm * dipolePerAmpAm2A);
    EXPECT_FLOAT_EQ(magnetorquer.voltage(), maxVoltageV);
}

TEST_F (ConfiguredMagnetorquer, SetDipoleConvertsToVoltage) {

    const float dipoleAm2        = 3.0f;
    const float expectedVoltageV = dipoleAm2 / dipolePerAmpAm2A * resistanceOhm;

    magnetorquer.setDipole(dipoleAm2);
    EXPECT_FLOAT_EQ(magnetorquer.voltage(), expectedVoltageV);
}

TEST_F (ConfiguredMagnetorquer, SetDipoleIsClamped) {

    const float dipoleAm2 = 1000.0f;

    // above max
    magnetorquer.setDipole(dipoleAm2);
    EXPECT_FLOAT_EQ(magnetorquer.voltage(), maxVoltageV);

    // below min
    magnetorquer.setDipole(-dipoleAm2);
    EXPECT_FLOAT_EQ(magnetorquer.voltage(), -maxVoltageV);
}

TEST_F (ConfiguredMagnetorquer, DeltaTimeZeroPreservesState) {

    const float dipoleAm2        = 3.0f;
    const float deltaTimeS       = 0.0f;
    const float warmupDeltaTimeS = 0.1f;

    magnetorquer.setDipole(dipoleAm2);
    magnetorquer.step(warmupDeltaTimeS);

    const float initialCurrentA = magnetorquer.current();
    const float impulseAm2S     = magnetorquer.step(deltaTimeS);

    const float expectedImpulseAm2S = 0.0f;
    EXPECT_FLOAT_EQ(impulseAm2S, expectedImpulseAm2S);
    EXPECT_FLOAT_EQ(magnetorquer.current(), initialCurrentA);
}

TEST_F (ConfiguredMagnetorquer, CurrentRisesExponentially) {

    const float dipoleAm2  = 3.0f;
    const float deltaTimeS = 0.5f;

    const float voltageV       = dipoleAm2 / dipolePerAmpAm2A * resistanceOhm;
    const float targetCurrentA = voltageV / resistanceOhm;
    const float timeConstantS  = inductanceH / resistanceOhm;

    magnetorquer.setDipole(dipoleAm2);
    magnetorquer.step(deltaTimeS);

    const float expectedCurrentA = targetCurrentA * (-std::expm1(-deltaTimeS / timeConstantS));
    const float tolerance        = 1e-5f;
    EXPECT_NEAR(magnetorquer.current(), expectedCurrentA, tolerance);
}

TEST_F (ConfiguredMagnetorquer, CurrentConvergesToTarget) {

    const float dipoleAm2  = 3.0f;
    const float voltageV   = dipoleAm2 / dipolePerAmpAm2A * resistanceOhm;
    const float deltaTimeS = 0.1f;
    const int   stepCount  = 100;

    magnetorquer.setDipole(dipoleAm2);
    for (int i = 0; i < stepCount; ++i) magnetorquer.step(deltaTimeS);

    const float expectedCurrentA = voltageV / resistanceOhm;
    const float tolerance        = 1e-4f;
    EXPECT_NEAR(magnetorquer.current(), expectedCurrentA, tolerance);
}

TEST_F (ConfiguredMagnetorquer, StepReturnsDipoleImpulse) {

    const float dipoleAm2  = 3.0f;
    const float deltaTimeS = 1.0f;

    const float voltageV       = dipoleAm2 / dipolePerAmpAm2A * resistanceOhm;
    const float targetCurrentA = voltageV / resistanceOhm;
    const float timeConstantS  = inductanceH / resistanceOhm;
    const float deltaCurrentA  = targetCurrentA * (-std::expm1(-deltaTimeS / timeConstantS));
    const float chargeC        = (targetCurrentA * deltaTimeS) - (deltaCurrentA * timeConstantS);

    magnetorquer.setDipole(dipoleAm2);
    const float impulseAm2S = magnetorquer.step(deltaTimeS);

    const float expectedImpulseAm2S = chargeC * dipolePerAmpAm2A;
    const float tolerance           = 1e-5f;
    EXPECT_NEAR(impulseAm2S, expectedImpulseAm2S, tolerance);
}

TEST_F (ConfiguredMagnetorquer, PositiveDipoleRaisesCurrent) {

    const float dipoleAm2  = 3.0f;
    const float deltaTimeS = 0.1f;

    magnetorquer.setDipole(dipoleAm2);
    const float impulseAm2S = magnetorquer.step(deltaTimeS);

    EXPECT_GT(impulseAm2S, 0.0f);
    EXPECT_GT(magnetorquer.current(), 0.0f);
}

TEST_F (ConfiguredMagnetorquer, NegativeDipoleLowersCurrent) {

    const float dipoleAm2  = -3.0f;
    const float deltaTimeS = 0.1f;

    magnetorquer.setDipole(dipoleAm2);
    const float impulseAm2S = magnetorquer.step(deltaTimeS);

    EXPECT_LT(impulseAm2S, 0.0f);
    EXPECT_LT(magnetorquer.current(), 0.0f);
}

TEST_F (ConfiguredMagnetorquer, StreamOutput) {

    std::ostringstream out;
    out << magnetorquer;

    const std::string expected =
        "Max Voltage: 10\nResistance: 2\nInductance: 1\nDipole per Amp: 3\nVoltage: 0\nCurrent: 0";
    EXPECT_EQ(out.str(), expected);
}
