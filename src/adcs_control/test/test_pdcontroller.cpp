#include <Eigen/Dense>
#include <gtest/gtest.h>
#include <sstream>
#include <string>

import adcs.PDController;

using adcs::PDController;
using Eigen::Vector3f;

TEST (PDController, DefaultsToZero) {

    // float
    {
        PDController<float> pd;

        EXPECT_FLOAT_EQ(pd.kP(), 0.0f);
        EXPECT_FLOAT_EQ(pd.kD(), 0.0f);
        EXPECT_FLOAT_EQ(pd.lastError(), 0.0f);
    }

    // Vector3f
    {
        PDController<Vector3f> pd;

        EXPECT_FLOAT_EQ(pd.kP(), 0.0f);
        EXPECT_FLOAT_EQ(pd.kD(), 0.0f);
        EXPECT_TRUE(pd.lastError().isZero());
    }
}

TEST (PDController, Setters) {

    const float kP = 2.0f;
    const float kD = 3.0f;

    // float
    {
        PDController<float> pd;
        pd.setKP(kP);
        pd.setKD(kD);

        EXPECT_FLOAT_EQ(pd.kP(), kP);
        EXPECT_FLOAT_EQ(pd.kD(), kD);
    }

    // Vector3f
    {
        PDController<Vector3f> pd;
        pd.setKP(kP);
        pd.setKD(kD);

        EXPECT_FLOAT_EQ(pd.kP(), kP);
        EXPECT_FLOAT_EQ(pd.kD(), kD);
    }
}

TEST (PDController, DeltaTimeZeroPreservesState) {

    const float kP = 2.0f;
    const float kD = 3.0f;

    const float deltaTime       = 0.0f;
    const float warmupDeltaTime = 0.1f;

    // float
    {
        const float current = 0.0f;
        const float goal    = 10.0f;
        const float error   = goal - current;

        const float expectedEffort = 0.0f;

        // current/goal overload
        {
            PDController<float> pd;
            pd.setKP(kP);
            pd.setKD(kD);

            pd.computeEffort(current, goal, warmupDeltaTime);
            const float initialError = pd.lastError();

            EXPECT_FLOAT_EQ(pd.computeEffort(current, goal, deltaTime), expectedEffort);
            EXPECT_FLOAT_EQ(pd.lastError(), initialError);
        }

        // error overload
        {
            PDController<float> pd;
            pd.setKP(kP);
            pd.setKD(kD);

            pd.computeEffort(error, warmupDeltaTime);
            const float initialError = pd.lastError();

            EXPECT_FLOAT_EQ(pd.computeEffort(error, deltaTime), expectedEffort);
            EXPECT_FLOAT_EQ(pd.lastError(), initialError);
        }
    }

    // Vector3f
    {
        const Vector3f current = Vector3f::Zero();
        const Vector3f goal    = Vector3f(10.0f, 11.0f, 12.0f);
        const Vector3f error   = goal - current;

        const Vector3f expectedEffort = Vector3f::Zero();

        // current/goal overload
        {
            PDController<Vector3f> pd;
            pd.setKP(kP);
            pd.setKD(kD);

            pd.computeEffort(current, goal, warmupDeltaTime);
            const Vector3f initialError = pd.lastError();

            EXPECT_EQ(pd.computeEffort(current, goal, deltaTime), expectedEffort);
            EXPECT_EQ(pd.lastError(), initialError);
        }

        // error overload
        {
            PDController<Vector3f> pd;
            pd.setKP(kP);
            pd.setKD(kD);

            pd.computeEffort(error, warmupDeltaTime);
            const Vector3f initialError = pd.lastError();

            EXPECT_EQ(pd.computeEffort(error, deltaTime), expectedEffort);
            EXPECT_EQ(pd.lastError(), initialError);
        }
    }
}

TEST (PDController, ProportionalOnly) {

    const float kP = 2.0f;

    const float deltaTime = 0.1f;

    // float
    {
        const float current = 0.0f;
        const float goal    = 10.0f;
        const float error   = goal - current;

        const float expectedEffort = kP * error;

        // current/goal overload
        {
            PDController<float> pd;
            pd.setKP(kP);

            EXPECT_FLOAT_EQ(pd.computeEffort(current, goal, deltaTime), expectedEffort);
            EXPECT_FLOAT_EQ(pd.lastError(), error);
        }

        // error overload
        {
            PDController<float> pd;
            pd.setKP(kP);

            EXPECT_FLOAT_EQ(pd.computeEffort(error, deltaTime), expectedEffort);
            EXPECT_FLOAT_EQ(pd.lastError(), error);
        }
    }

    // Vector3f
    {
        const Vector3f current = Vector3f::Zero();
        const Vector3f goal    = Vector3f(10.0f, 11.0f, 12.0f);
        const Vector3f error   = goal - current;

        const Vector3f expectedEffort = kP * error;

        // current/goal overload
        {
            PDController<Vector3f> pd;
            pd.setKP(kP);

            EXPECT_EQ(pd.computeEffort(current, goal, deltaTime), expectedEffort);
            EXPECT_EQ(pd.lastError(), error);
        }

        // error overload
        {
            PDController<Vector3f> pd;
            pd.setKP(kP);

            EXPECT_EQ(pd.computeEffort(error, deltaTime), expectedEffort);
            EXPECT_EQ(pd.lastError(), error);
        }
    }
}

TEST (PDController, DerivativeUsesPreviousError) {

    const float kP = 2.0f;
    const float kD = 3.0f;

    const float deltaTime = 0.1f;

    // float
    {
        const float goal         = 10.0f;
        const float initialError = 0.0f;

        const float firstCurrent = 0.0f;
        const float firstError   = goal - firstCurrent;
        const float firstEffort  = kP * firstError + kD * (firstError - initialError) / deltaTime;

        const float secondCurrent = 1.0f;
        const float secondError   = goal - secondCurrent;
        const float secondEffort  = kP * secondError + kD * (secondError - firstError) / deltaTime;

        // current/goal overload
        {
            PDController<float> pd;
            pd.setKP(kP);
            pd.setKD(kD);

            EXPECT_FLOAT_EQ(pd.computeEffort(firstCurrent, goal, deltaTime), firstEffort);
            EXPECT_FLOAT_EQ(pd.lastError(), firstError);
            EXPECT_FLOAT_EQ(pd.computeEffort(secondCurrent, goal, deltaTime), secondEffort);
            EXPECT_FLOAT_EQ(pd.lastError(), secondError);
        }

        // error overload
        {
            PDController<float> pd;
            pd.setKP(kP);
            pd.setKD(kD);

            EXPECT_FLOAT_EQ(pd.computeEffort(firstError, deltaTime), firstEffort);
            EXPECT_FLOAT_EQ(pd.lastError(), firstError);
            EXPECT_FLOAT_EQ(pd.computeEffort(secondError, deltaTime), secondEffort);
            EXPECT_FLOAT_EQ(pd.lastError(), secondError);
        }
    }

    // Vector3f
    {
        const Vector3f goal         = Vector3f(10.0f, 11.0f, 12.0f);
        const Vector3f initialError = Vector3f::Zero();

        const Vector3f firstCurrent = Vector3f::Zero();
        const Vector3f firstError   = goal - firstCurrent;
        const Vector3f firstEffort  = kP * firstError + kD * ((firstError - initialError) / deltaTime);

        const Vector3f secondCurrent = Vector3f(1.0f, 2.0f, 3.0f);
        const Vector3f secondError   = goal - secondCurrent;
        const Vector3f secondEffort  = kP * secondError + kD * ((secondError - firstError) / deltaTime);

        // current/goal overload
        {
            PDController<Vector3f> pd;
            pd.setKP(kP);
            pd.setKD(kD);

            EXPECT_EQ(pd.computeEffort(firstCurrent, goal, deltaTime), firstEffort);
            EXPECT_EQ(pd.lastError(), firstError);
            EXPECT_EQ(pd.computeEffort(secondCurrent, goal, deltaTime), secondEffort);
            EXPECT_EQ(pd.lastError(), secondError);
        }

        // error overload
        {
            PDController<Vector3f> pd;
            pd.setKP(kP);
            pd.setKD(kD);

            EXPECT_EQ(pd.computeEffort(firstError, deltaTime), firstEffort);
            EXPECT_EQ(pd.lastError(), firstError);
            EXPECT_EQ(pd.computeEffort(secondError, deltaTime), secondEffort);
            EXPECT_EQ(pd.lastError(), secondError);
        }
    }
}

TEST (PDController, StreamOutput) {

    const float kP = 2.0f;
    const float kD = 3.0f;

    // float
    {
        const std::string expected = "kP: 2\nkD: 3\nlastError: 0\n";

        PDController<float> pd;
        pd.setKP(kP);
        pd.setKD(kD);

        std::ostringstream out;
        out << pd;

        EXPECT_EQ(out.str(), expected);
    }

    // Vector3f
    {
        const std::string expected = "kP: 2\nkD: 3\nlastError: 0\n0\n0\n";

        PDController<Vector3f> pd;
        pd.setKP(kP);
        pd.setKD(kD);

        std::ostringstream out;
        out << pd;

        EXPECT_EQ(out.str(), expected);
    }
}
