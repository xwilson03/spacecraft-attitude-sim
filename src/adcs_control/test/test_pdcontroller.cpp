#include <Eigen/Dense>
#include <gtest/gtest.h>
#include <sstream>
#include <string>

import adcs.PDController;

using adcs::PDController;
using Eigen::Vector3f;

struct ConfiguredPDController : testing::Test {

    static constexpr float kP = 2.0f;
    static constexpr float kD = 3.0f;

    PDController<float>    pdFloat;
    PDController<Vector3f> pdVector3f;

    void SetUp () override {
        pdFloat.setKP(kP);
        pdFloat.setKD(kD);

        pdVector3f.setKP(kP);
        pdVector3f.setKD(kD);
    }
};

TEST (PDController, DefaultsToZeroFloat) {

    PDController<float> pd;

    EXPECT_FLOAT_EQ(pd.kP(), 0.0f);
    EXPECT_FLOAT_EQ(pd.kD(), 0.0f);
    EXPECT_FLOAT_EQ(pd.lastError(), 0.0f);
}

TEST (PDController, DefaultsToZeroVector3f) {

    PDController<Vector3f> pd;

    EXPECT_FLOAT_EQ(pd.kP(), 0.0f);
    EXPECT_FLOAT_EQ(pd.kD(), 0.0f);
    EXPECT_TRUE(pd.lastError().isZero());
}

TEST_F (ConfiguredPDController, SettersFloat) {

    EXPECT_FLOAT_EQ(pdFloat.kP(), kP);
    EXPECT_FLOAT_EQ(pdFloat.kD(), kD);
}

TEST_F (ConfiguredPDController, SettersVector3f) {

    EXPECT_FLOAT_EQ(pdVector3f.kP(), kP);
    EXPECT_FLOAT_EQ(pdVector3f.kD(), kD);
}

TEST_F (ConfiguredPDController, DeltaTimeZeroPreservesStateFloat) {

    const float current         = 0.0f;
    const float goal            = 10.0f;
    const float deltaTime       = 0.0f;
    const float warmupDeltaTime = 0.1f;

    pdFloat.computeEffort(current, goal, warmupDeltaTime);

    const float initialError = pdFloat.lastError();
    const float effort       = pdFloat.computeEffort(current, goal, deltaTime);

    EXPECT_FLOAT_EQ(effort, 0.0f);
    EXPECT_FLOAT_EQ(pdFloat.lastError(), initialError);
}

TEST_F (ConfiguredPDController, DeltaTimeZeroPreservesStateFloatError) {

    const float error           = 10.0f;
    const float deltaTime       = 0.0f;
    const float warmupDeltaTime = 0.1f;

    pdFloat.computeEffort(error, warmupDeltaTime);

    const float initialError = pdFloat.lastError();
    const float effort       = pdFloat.computeEffort(error, deltaTime);

    EXPECT_FLOAT_EQ(effort, 0.0f);
    EXPECT_FLOAT_EQ(pdFloat.lastError(), initialError);
}

TEST_F (ConfiguredPDController, DeltaTimeZeroPreservesStateVector3f) {

    const Vector3f current         = Vector3f::Zero();
    const Vector3f goal            = Vector3f(10.0f, 11.0f, 12.0f);
    const float    deltaTime       = 0.0f;
    const float    warmupDeltaTime = 0.1f;

    pdVector3f.computeEffort(current, goal, warmupDeltaTime);

    const Vector3f initialError = pdVector3f.lastError();
    const Vector3f effort       = pdVector3f.computeEffort(current, goal, deltaTime);

    const Vector3f expectedEffort = Vector3f::Zero();
    EXPECT_EQ(effort, expectedEffort);
    EXPECT_EQ(pdVector3f.lastError(), initialError);
}

TEST_F (ConfiguredPDController, DeltaTimeZeroPreservesStateVector3fError) {

    const Vector3f error           = Vector3f(10.0f, 11.0f, 12.0f);
    const float    deltaTime       = 0.0f;
    const float    warmupDeltaTime = 0.1f;

    pdVector3f.computeEffort(error, warmupDeltaTime);

    const Vector3f initialError = pdVector3f.lastError();
    const Vector3f effort       = pdVector3f.computeEffort(error, deltaTime);

    const Vector3f expectedEffort = Vector3f::Zero();
    EXPECT_EQ(effort, expectedEffort);
    EXPECT_EQ(pdVector3f.lastError(), initialError);
}

TEST_F (ConfiguredPDController, ProportionalOnlyFloat) {

    const float current   = 0.0f;
    const float goal      = 10.0f;
    const float deltaTime = 0.1f;
    const float noKD      = 0.0f;

    const float error = goal - current;

    pdFloat.setKD(noKD);
    const float effort = pdFloat.computeEffort(current, goal, deltaTime);

    const float expectedEffort = kP * error;
    EXPECT_FLOAT_EQ(effort, expectedEffort);
    EXPECT_FLOAT_EQ(pdFloat.lastError(), error);
}

TEST_F (ConfiguredPDController, ProportionalOnlyFloatError) {

    const float error     = 10.0f;
    const float deltaTime = 0.1f;
    const float noKD      = 0.0f;

    pdFloat.setKD(noKD);
    const float effort = pdFloat.computeEffort(error, deltaTime);

    const float expectedEffort = kP * error;
    EXPECT_FLOAT_EQ(effort, expectedEffort);
    EXPECT_FLOAT_EQ(pdFloat.lastError(), error);
}

TEST_F (ConfiguredPDController, ProportionalOnlyVector3f) {

    const Vector3f current   = Vector3f::Zero();
    const Vector3f goal      = Vector3f(10.0f, 11.0f, 12.0f);
    const float    deltaTime = 0.1f;
    const float    noKD      = 0.0f;

    const Vector3f error = goal - current;

    pdVector3f.setKD(noKD);
    const Vector3f effort = pdVector3f.computeEffort(current, goal, deltaTime);

    const Vector3f expectedEffort = kP * error;
    EXPECT_EQ(effort, expectedEffort);
    EXPECT_EQ(pdVector3f.lastError(), error);
}

TEST_F (ConfiguredPDController, ProportionalOnlyVector3fError) {

    const Vector3f error     = Vector3f(10.0f, 11.0f, 12.0f);
    const float    deltaTime = 0.1f;
    const float    noKD      = 0.0f;

    pdVector3f.setKD(noKD);
    const Vector3f effort = pdVector3f.computeEffort(error, deltaTime);

    const Vector3f expectedEffort = kP * error;
    EXPECT_EQ(effort, expectedEffort);
    EXPECT_EQ(pdVector3f.lastError(), error);
}

TEST_F (ConfiguredPDController, DerivativeUsesPreviousErrorFloat) {

    const float goal         = 10.0f;
    const float initialError = 0.0f;
    const float deltaTime    = 0.1f;

    const float firstCurrent = 0.0f;
    const float firstError   = goal - firstCurrent;

    const float secondCurrent = 1.0f;
    const float secondError   = goal - secondCurrent;

    const float firstEffort         = pdFloat.computeEffort(firstCurrent, goal, deltaTime);
    const float firstResult         = pdFloat.lastError();
    const float expectedFirstEffort = kP * firstError + kD * (firstError - initialError) / deltaTime;

    const float secondEffort         = pdFloat.computeEffort(secondCurrent, goal, deltaTime);
    const float secondResult         = pdFloat.lastError();
    const float expectedSecondEffort = kP * secondError + kD * (secondError - firstError) / deltaTime;

    EXPECT_FLOAT_EQ(firstEffort, expectedFirstEffort);
    EXPECT_FLOAT_EQ(firstResult, firstError);

    EXPECT_FLOAT_EQ(secondEffort, expectedSecondEffort);
    EXPECT_FLOAT_EQ(secondResult, secondError);
}

TEST_F (ConfiguredPDController, DerivativeUsesPreviousErrorFloatError) {

    const float initialError = 0.0f;
    const float deltaTime    = 0.1f;
    const float firstError   = 10.0f;
    const float secondError  = 9.0f;

    const float firstEffort         = pdFloat.computeEffort(firstError, deltaTime);
    const float firstResult         = pdFloat.lastError();
    const float expectedFirstEffort = kP * firstError + kD * (firstError - initialError) / deltaTime;

    const float secondEffort         = pdFloat.computeEffort(secondError, deltaTime);
    const float secondResult         = pdFloat.lastError();
    const float expectedSecondEffort = kP * secondError + kD * (secondError - firstError) / deltaTime;

    EXPECT_FLOAT_EQ(firstEffort, expectedFirstEffort);
    EXPECT_FLOAT_EQ(firstResult, firstError);

    EXPECT_FLOAT_EQ(secondEffort, expectedSecondEffort);
    EXPECT_FLOAT_EQ(secondResult, secondError);
}

TEST_F (ConfiguredPDController, DerivativeUsesPreviousErrorVector3f) {

    const Vector3f goal         = Vector3f(10.0f, 11.0f, 12.0f);
    const Vector3f initialError = Vector3f::Zero();
    const float    deltaTime    = 0.1f;

    const Vector3f firstCurrent = Vector3f::Zero();
    const Vector3f firstError   = goal - firstCurrent;

    const Vector3f secondCurrent = Vector3f(1.0f, 2.0f, 3.0f);
    const Vector3f secondError   = goal - secondCurrent;

    const Vector3f firstEffort         = pdVector3f.computeEffort(firstCurrent, goal, deltaTime);
    const Vector3f firstResult         = pdVector3f.lastError();
    const Vector3f expectedFirstEffort = kP * firstError + kD * ((firstError - initialError) / deltaTime);

    const Vector3f secondEffort         = pdVector3f.computeEffort(secondCurrent, goal, deltaTime);
    const Vector3f secondResult         = pdVector3f.lastError();
    const Vector3f expectedSecondEffort = kP * secondError + kD * ((secondError - firstError) / deltaTime);

    EXPECT_EQ(firstEffort, expectedFirstEffort);
    EXPECT_EQ(firstResult, firstError);

    EXPECT_EQ(secondEffort, expectedSecondEffort);
    EXPECT_EQ(secondResult, secondError);
}

TEST_F (ConfiguredPDController, DerivativeUsesPreviousErrorVector3fError) {

    const Vector3f initialError = Vector3f::Zero();
    const float    deltaTime    = 0.1f;
    const Vector3f firstError   = Vector3f(10.0f, 11.0f, 12.0f);
    const Vector3f secondError  = Vector3f(9.0f, 9.0f, 9.0f);

    const Vector3f firstEffort         = pdVector3f.computeEffort(firstError, deltaTime);
    const Vector3f firstResult         = pdVector3f.lastError();
    const Vector3f expectedFirstEffort = kP * firstError + kD * ((firstError - initialError) / deltaTime);

    const Vector3f secondEffort         = pdVector3f.computeEffort(secondError, deltaTime);
    const Vector3f secondResult         = pdVector3f.lastError();
    const Vector3f expectedSecondEffort = kP * secondError + kD * ((secondError - firstError) / deltaTime);

    EXPECT_EQ(firstEffort, expectedFirstEffort);
    EXPECT_EQ(firstResult, firstError);

    EXPECT_EQ(secondEffort, expectedSecondEffort);
    EXPECT_EQ(secondResult, secondError);
}

TEST_F (ConfiguredPDController, StreamOutputFloat) {

    std::ostringstream out;
    out << pdFloat;

    const std::string expected = "kP: 2\nkD: 3\nlastError: 0\n";
    EXPECT_EQ(out.str(), expected);
}

TEST_F (ConfiguredPDController, StreamOutputVector3f) {

    std::ostringstream out;
    out << pdVector3f;

    const std::string expected = "kP: 2\nkD: 3\nlastError: 0\n0\n0\n";
    EXPECT_EQ(out.str(), expected);
}
